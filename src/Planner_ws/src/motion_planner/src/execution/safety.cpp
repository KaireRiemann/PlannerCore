#include "runtime/navigation.hpp"
#include "planning/continuation.hpp"

namespace motion_planner::navigation {

void Navigation::refreshBackup(double now_s) {
    const auto &active = status_.executing;
    if (rolling_.valid() && rolling_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        const auto result = rolling_.get();
        const auto &ready = result.flight;
        status_.cycle.rolling_worker_ms = result.worker_ms;
        status_.cycle.rolling_ms = elapsedMs(launched_);
        if (ready && active && ready->parent == status_.sequence && ready->start_s > now_s &&
            !status_.hazard && ready->review(*last_->view, settings_, now_s) == Verdict::Clear) {
            standby_ = ready;
            status_.cycle.refreshed = true;
        }
    }
    if (!active || active->braking || status_.hazard || status_.backup || status_.scheduled || rolling_.valid() ||
        now_s < next_backup_s_ || (standby_ && standby_->start_s > now_s + settings_.lead_s)) {
        return;
    }

    // 只更新备用分支，不移动风险期间锁定的分离点。正常主轨始终自带停车尾段。
    // 余量充分时覆盖两个重试周期，减少重复刷新。窄道保留更近的分离点。
    const double renewal_s = active->extra_clearance ? 2 * settings_.replan_s : settings_.replan_s;
    const double split_s = now_s + settings_.lead_s + renewal_s + handoff_guard_s;
    const double end_s = active->start_s + active->ends_s.back();
    if (split_s + settings_.lead_s >= end_s) {
        return;
    }
    Request stop;
    stop.generation = active->generation;
    stop.parent = status_.sequence;
    stop.previous = active;
    stop.sample = last_;
    stop.switch_s = split_s;
    stop.reuse_until_s = end_s;
    stop.head = active->evaluate(split_s);
    launched_ = Clock::now();
    stop.deadline = launched_ + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(settings_.lead_s - handoff_guard_s));
    next_backup_s_ = now_s + settings_.replan_s;
    rolling_ = std::async(std::launch::async, [stop = std::move(stop), settings = settings_] {
        const auto start = Clock::now();
        auto flight = prepareStop(stop, settings);
        return TimedStop{std::move(flight), elapsedMs(start)};
    });
}

void Navigation::emergency() {
    ++status_.emergencies;
    const auto cause = status_.hazard;
    revoke();
    status_.hazard = cause;
    status_.fault = FaultCause::NoSafeStop;
    status_.phase = Phase::Fault;
}

Plan Navigation::reserve(double now_s) const {
    const auto &active = *status_.executing;
    Request stop;
    stop.sample = last_;
    stop.generation = status_.generation;
    stop.parent = status_.sequence;
    stop.previous = status_.executing;
    stop.reuse_until_s = status_.hazard->clear_until_s;

    // 留出调度余量，倒序检查分离点并始终包含当前点。每个停车候选须独立复核到停止。
    const double latest_s = status_.hazard->clear_until_s - handoff_guard_s;
    // 主轨切换时一同提交的分支可保底。先寻找更晚的机会，给正常重试保留时间。
    const auto &prepared = standby_ ? standby_ : active.prepared;
    const bool available = prepared && prepared->parent == status_.sequence &&
        prepared->start_s >= now_s && prepared->start_s <= latest_s &&
        prepared->review(*last_->view, settings_, now_s) == Verdict::Clear;
    const double step_s = settings_.lead_s / 2.0;
    constexpr int max_probes = 20;
    const double step_limit_s = std::max(step_s, (latest_s - now_s) / max_probes);
    for (int probe = 0; probe <= max_probes; ++probe) {
        stop.switch_s = probe == max_probes ? now_s : std::max(now_s, latest_s - probe * step_limit_s);
        if (available && stop.switch_s <= prepared->start_s) {
            return prepared;
        }
        stop.head = active.evaluate(stop.switch_s);
        if (auto flight = brake(stop, settings_)) {
            return flight;
        }
        if (stop.switch_s == now_s) {
            break;
        }
    }
    // 仅当前分离点仍可用。先尝试紧凑的连续 jerk 制动，再尝试向障碍侧面偏移停车。
    if (auto compact = jerkStop(stop, settings_)) {
        return compact;
    }
    return offsetBrake(stop, settings_);
}

void Navigation::protect(double now_s) {
    auto &backup = status_.backup;
    auto &pending = status_.scheduled;
    const auto &map = *last_->view;
    const auto prior = std::move(proof_map_);
    const auto report = status_.executing->updateForecast(map, settings_, now_s, prior.get(),
                                                         status_.cycle.reused_proofs);
    if (report.verdict == Verdict::Clear) {
        proof_map_ = last_->view;
        status_.hazard.reset();
        // 主动取消或暂停时优先使用最近可行停车，若不可行则仍有已认证的主轨到停。
        const bool stopping = (paused_ || !status_.goal_m) && !status_.executing->braking;
        // 到期帧先复核已锁定的暂停分支，交给 advance 同周期接管，不能因起点已到而丢弃。
        if (stopping && backup && backup->parent == status_.sequence &&
            backup->review(map, settings_, now_s) == Verdict::Clear) {
            return;
        }
        if (stopping && standby_ && standby_->parent == status_.sequence && standby_->start_s >= now_s &&
            standby_->review(map, settings_, now_s) == Verdict::Clear) {
            backup = standby_;
        } else {
            backup.reset();
        }
        return;
    }

    // 旧轨仅执行至接续点。优先检查该组合，不用旧轨被替换的尾段否决新轨。
    if (!status_.hazard) {
        if (job_.valid() && !urgent_job_) {
            status_.cycle.preempted = true;
            interrupt();
        }
        ++status_.forecasts;
    }
    status_.hazard = report;
    next_s_ = now_s;
    if (pending && pending->start_s <= report.clear_until_s) {
        return;
    }
    if (pending) {
        pending.reset();
        ++status_.rejected;
    }

    // 已有停车机会不能随控制时钟滑动，只有旧分支失效才重新选取。
    if (backup && backup->start_s <= report.clear_until_s &&
        backup->review(map, settings_, now_s) == Verdict::Clear) {
        return;
    }
    const auto start = Clock::now();
    backup = reserve(now_s);
    status_.cycle.reserve_ms += elapsedMs(start);
    if (!backup) {
        emergency();
        return;
    }
    ++status_.reserves;
}

}  // namespace motion_planner::navigation
