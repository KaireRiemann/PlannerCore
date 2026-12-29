#include "runtime/navigation.hpp"
#include "planning/continuation.hpp"
#include <stdexcept>

namespace motion_planner::navigation {

Navigation::Navigation(Settings settings) : settings_(std::move(settings)) {
    if (!settings_.isValid()) {
        throw std::invalid_argument("invalid navigation options");
    }
}

void Navigation::invalidate() {
    memory_ = {};
    explore_after_s_ = 0;
    opening_ = false;
    status_.channels.clear();
    refresh_ = true;
    discard_job_ = job_.valid();
    status_.scheduled.reset();
    inside_s_.reset();
    next_s_ = 0.0;
}

void Navigation::setGoal(const Position &goal_m) {
    const bool duplicate = status_.goal_m && *status_.goal_m == goal_m && status_.phase != Phase::Arrived;
    if (!goal_m.allFinite() || duplicate || status_.phase == Phase::Fault) {
        return;
    }
    ++status_.generation;
    invalidate();
    status_.goal_m = goal_m;
    status_.plan_ms = 0.0;
}

bool Navigation::resetFault(const Sample &sample, double now_s) {
    if (status_.phase != Phase::Fault || !sample || !sample->isValid() || !sample->velocity_m_s ||
        !std::isfinite(now_s) || sample->velocity_m_s->norm() > settings_.tolerance_m_s) {
        return false;
    }
    const double measured_s = sample->view->stampNs() / ns_per_s;
    if (now_s < measured_s || now_s - measured_s > settings_.timeout_s ||
        (status_.fault != FaultCause::Clock && measured_s <= previous_s_) || sample == last_) {
        return false;
    }

    // 仅对实测静止位置放行，丢弃旧代次与异步结果，保留全部历史计数。
    const Query query{static_cast<std::uint64_t>(std::ceil((now_s + settings_.lead_s) * ns_per_s)),
                      static_cast<std::uint64_t>(settings_.evidence_s * ns_per_s), settings_.half_extent_m};
    if (sample->view->checkSegment(sample->position_m, sample->position_m, query) != Verdict::Clear) {
        return false;
    }
    cancel();
    status_.executing.reset();
    status_.hazard.reset();
    status_.backup.reset();
    paused_ = false;
    previous_s_ = now_s;
    last_ = sample;
    status_.fault = FaultCause::None;
    status_.phase = Phase::WaitGoal;
    return true;
}

void Navigation::cancel() {
    ++status_.generation;
    invalidate();
    status_.goal_m.reset();
}

void Navigation::pause(bool paused) {
    if (paused_ != paused) {
        paused_ = paused;
        invalidate();
    }
}

void Navigation::revoke() {
    if (status_.executing || status_.scheduled || (job_.valid() && last_)) {
        ++status_.revoked;
        invalidate();
    }
    status_.executing.reset();
    proof_map_.reset();
    terminal_s_.reset();
    status_.hazard.reset();
    status_.backup.reset();
    inside_s_.reset();
}

void Navigation::start(double now_s, bool refine_final) {
    Request request;
    request.memory = memory_;
    request.refine_final = refine_final;
    opening_ = false;
    const double stride_s = settings_.search.edge_m / settings_.cruise_m_s;
    explore_after_s_ = now_s + stride_s / 2;
    request.sample = last_;
    request.goal_m = *status_.goal_m;
    request.generation = status_.generation;
    request.parent = status_.sequence;
    request.switch_s = now_s + settings_.lead_s;
    const auto lead = std::chrono::duration<double>(settings_.lead_s - handoff_guard_s);
    request.deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(lead);

    // 在旧轨未来状态接续。没有旧轨时必须已有静止反馈。
    if (status_.executing) {
        request.head = status_.executing->evaluate(request.switch_s);
        // 换目标与制动后仅继承边界。风险时只取制动分离点前的安全引导。
        const auto &active = status_.executing;
        if (active->generation == request.generation && !active->braking) {
            request.previous = active;
            if (status_.backup) {
                request.reuse_until_s = status_.backup->start_s;
            }
        }
        ++status_.replans;
        if (status_.hazard) {
            ++status_.urgent_attempts;
        }
    } else {
        request.head.col(Location) = last_->position_m;
    }
    next_s_ = now_s + settings_.replan_s;
    discard_job_ = false;
    moving_job_ = static_cast<bool>(status_.executing);
    urgent_job_ = status_.hazard.has_value();
    job_ = std::async(std::launch::async, plan, request, settings_);
}

bool Navigation::canResume(const Plan &candidate, double now_s) const {
    if (!status_.executing || !status_.executing->braking || status_.hazard) {
        return true;
    }

    // 刹车已接管，恢复飞行时需在最新地图重证主动停车和主轨的附加余量。
    // 不具备这些条件时继续既有减速，停车后从真实静止反馈规划。
    auto padded = settings_;
    padded.half_extent_m += settings_.search_margin_m;
    return candidate->prepared &&
           candidate->prepared->review(*last_->view, settings_, now_s) == Verdict::Clear &&
           candidate->review(*last_->view, padded, now_s) == Verdict::Clear;
}

void Navigation::collect(double now_s) {
    if (!job_.valid() || job_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        return;
    }
    Result result = job_.get();
    if (discard_job_) {
        return;
    }
    // 只继承同一目标的几何提示，保留原轨或候选被拒也要推进已探索时间。
    if (result.memory.generation == status_.generation && result.memory.isValid()) {
        memory_ = std::move(result.memory);
    }
    status_.channels = std::move(result.channels);
    status_.cycle.completed = result.stages;
    status_.cycle.replan = moving_job_;
    status_.cycle.urgent = urgent_job_;

    // 旧快照上留一个调度保护间隔再试，新地图会立即唤醒，防止短时重复求解。
    if (status_.hazard) {
        next_s_ = now_s + handoff_guard_s;
    }
    status_.last = result.outcome;
    status_.plan_ms = result.elapsed_ms;
    const auto &candidate = result.flight;
    if (result.outcome == Outcome::KeptActive) {
        return;
    }
    if (!result.isValid() || !candidate) {
        ++status_.rejected;
        return;
    }

    // 允许地图滚动，但必须用当前证据复核。不能回填已经错过的切换点。
    if (candidate->generation != status_.generation || candidate->parent != status_.sequence ||
        now_s >= candidate->start_s || !status_.goal_m || paused_) {
        ++status_.rejected;
        return;
    }
    if (candidate->review(*last_->view, settings_, now_s) != Verdict::Clear || !canResume(candidate, now_s)) {
        ++status_.rejected;
        status_.last = Outcome::Unverified;
        return;
    }
    if (status_.backup && candidate->start_s > status_.backup->start_s) {
        ++status_.rejected;
        return;
    }
    status_.scheduled = candidate;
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
    const auto &prepared = active.prepared;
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
        backup.reset();
        return;
    }

    // 旧轨仅执行至接续点。优先检查该组合，不用旧轨被替换的尾段否决新轨。
    if (!status_.hazard) {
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

bool Navigation::commit(Plan candidate) {
    auto &active = status_.executing;
    if (candidate->parent != status_.sequence) {
        return false;
    }

    // 以计划切换时刻核对四阶状态，控制器晚一个采样周期也不重置多项式相位。
    if (active) {
        const double switch_s = candidate->start_s;
        const State difference = active->evaluate(switch_s) - candidate->evaluate(switch_s);
        const double error = difference.cwiseAbs().maxCoeff();
        constexpr double join_tolerance = 1e-7;
        if (!difference.allFinite() || error > join_tolerance) {
            return false;
        }
        status_.join_error = std::max(status_.join_error, error);
        status_.max_error = status_.max_error.cwiseMax(difference.cwiseAbs()).eval();
        ++status_.joins;
        if (!candidate->braking) {
            // 只统计同任务、两条正常轨迹之间真正执行的换道。备选解和落选计划均不计。
            if (!active->braking && active->generation == candidate->generation &&
                active->channel_id != candidate->channel_id) {
                ++status_.channel_switches;
            }
            ++status_.replacements;
            if (status_.hazard) {
                ++status_.recoveries;
            }
        }
    } else if ((last_->position_m - candidate->route.guide_m.front()).norm() > settings_.tolerance_m ||
               last_->velocity_m_s->norm() > settings_.tolerance_m_s) {
        return false;
    }

    // 只有实际切入才计制动。接管后所有旧父轨的作业和预报失效。
    if (candidate->braking) {
        status_.channels.clear();
        ++status_.brakes;
        next_s_ = candidate->start_s;
        discard_job_ = job_.valid();
    }
    if (candidate->route.expanded > 0) {
        ++status_.searches;
    }
    if (candidate->reused_edges > 0) {
        ++status_.reused_plans;
        status_.reused_edges += candidate->reused_edges;
        status_.reused_boxes += candidate->reused_boxes;
    }
    proof_map_.reset();
    active = std::move(candidate);
    status_.backup.reset();
    status_.hazard.reset();
    status_.scheduled.reset();
    ++status_.sequence;
    return true;
}

void Navigation::advance(double now_s, bool updated) {
    auto &pending = status_.scheduled;
    if (updated && pending && (pending->review(*last_->view, settings_, now_s) != Verdict::Clear ||
                               !canResume(pending, now_s))) {
        pending.reset();
        ++status_.rejected;
        next_s_ = now_s;
    }
    if (status_.executing && (updated || refresh_)) {
        protect(now_s);
    }
    refresh_ = false;

    // 正常切换优先。候选被拒时原计划继续计时，不能因为没有新地图错过制动点。
    if (pending && now_s >= pending->start_s) {
        if (commit(pending)) {
            return;
        }
        ++status_.rejected;
        pending.reset();
        if (status_.hazard) {
            protect(now_s);
        }
    }
    if (!pending && status_.backup && now_s >= status_.backup->start_s && !commit(status_.backup)) {
        emergency();
    }
}

void Navigation::dispatch(double now_s, bool updated) {
    const auto &active = status_.executing;
    const bool stopped = last_->velocity_m_s->norm() <= settings_.tolerance_m_s;
    if (!status_.goal_m || paused_) {
        status_.phase = paused_ ? Phase::Paused : Phase::WaitGoal;
        if (active || !stopped) {
            status_.phase = Phase::Stopping;
        }
        return;
    }

    // 已输出末端后等待实测时间越过停车点。延迟的运动中样本不能触发静止起飞或驻留。
    if (!active && terminal_s_) {
        if (last_->view->stampNs() / ns_per_s < *terminal_s_) {
            status_.phase = Phase::Stopping;
            return;
        }
        terminal_s_.reset();
    }

    // 近处已命中的目标不能通过容差判为到达，也不再沿障碍边缘反复发起短程作业。
    const double distance_m = (last_->position_m - *status_.goal_m).norm();
    const bool near = distance_m <= settings_.tolerance_m;
    if (!active && stopped && distance_m <= settings_.search.edge_m) {
        const Query query{static_cast<std::uint64_t>(std::ceil(now_s * ns_per_s)),
                          static_cast<std::uint64_t>(settings_.evidence_s * ns_per_s), settings_.half_extent_m};
        const auto &goal = *status_.goal_m;
        const auto verdict = last_->view->checkSegment(goal, goal, query);
        if (verdict == Verdict::Blocked || (near && verdict != Verdict::Clear)) {
            invalidate();
            status_.phase = verdict == Verdict::Blocked ? Phase::GoalBlocked : Phase::Recovery;
            return;
        }
    }

    // 到达只能由多帧真实里程计证明，重复读取同一帧不能推进驻留时长。
    if (!active && stopped && near) {
        discard_job_ = job_.valid();
        const double measured_s = last_->view->stampNs() / ns_per_s;
        inside_s_ = inside_s_.value_or(measured_s);
        status_.phase = measured_s - *inside_s_ >= settings_.settle_s ? Phase::Arrived : Phase::Settling;
        status_.scheduled.reset();
        return;
    }
    inside_s_.reset();
    const bool connected = !status_.hazard && active && active->generation == status_.generation && active->route.final;
    const double switch_s = now_s + settings_.lead_s;
    const bool before_brake = !status_.backup || switch_s + handoff_guard_s <= status_.backup->start_s;
    const bool can_join = active && switch_s < active->start_s + active->ends_s.back() && before_brake;
    const bool idle = !job_.valid() && !status_.scheduled && now_s >= next_s_;
    // 安全检查在 advance 独立推进。普通滚动每走半条种子边刷新，低余量和风险不等待。
    const bool healthy = active && !active->braking && !status_.hazard &&
                         active->generation == status_.generation;
    const double guard_s = settings_.max_speed_m_s / settings_.max_acceleration_m_s2 +
                           settings_.search.edge_m / settings_.cruise_m_s + settings_.replan_s;
    const bool sufficient = healthy && active->start_s + active->ends_s.back() > switch_s + guard_s;
    if (sufficient && now_s < explore_after_s_ && !opening_ && !paused_ && status_.goal_m) {
        status_.phase = Phase::Executing;
        return;
    }
    if (idle && !connected && (can_join || (!active && stopped))) {
        start(now_s, false);
    }

    // 安全终段通常不再发起作业。新地图到来且剩余弧长明显绕行时，再从同戳状态择优。
    if (idle && connected && updated && can_join &&
        active->start_s + active->ends_s.back() > switch_s + settings_.replan_s + handoff_guard_s) {
        const Position from = active->evaluate(switch_s).col(Location);
        const double direct_m = (*status_.goal_m - from).norm();
        if (active->remainingLengthM(switch_s) > direct_m + settings_.search.edge_m) {
            start(now_s, true);
        }
    }
    status_.phase = Phase::Recovery;
    if (active) {
        status_.phase = active->braking ? Phase::Stopping : Phase::Executing;
    } else if (job_.valid() || status_.scheduled) {
        status_.phase = Phase::Planning;
    }
}

bool Navigation::shortcutOpened(const Sample &sample, double now_s) const {
    if (!last_ || !status_.executing) {
        return false;
    }
    const auto &current = *sample->view;
    const Position center = status_.executing->evaluate(now_s + settings_.lead_s).col(Location);
    const Position endpoint = status_.executing->route.guide_m.back();
    const Box area{center.cwiseMin(endpoint), center.cwiseMax(endpoint)};
    if (!current.mayOpen(*last_->view, area)) {
        return false;
    }

    // 查询仅用于提前唤醒探索，提交仍按实际使用时刻覆盖整条曲线。
    const Query query{static_cast<std::uint64_t>(std::ceil((now_s + settings_.lead_s) * ns_per_s)),
                      static_cast<std::uint64_t>(settings_.evidence_s * ns_per_s), settings_.half_extent_m};
    return last_->view->checkSegment(center, endpoint, query) != Verdict::Clear &&
           current.checkSegment(center, endpoint, query) == Verdict::Clear;
}

std::optional<State> Navigation::tick(Sample sample, double now_s) {
    status_.cycle = {};
    if (status_.phase == Phase::Fault) {
        return std::nullopt;
    }
    if (!std::isfinite(now_s) || now_s < previous_s_) {
        revoke();
        status_.fault = FaultCause::Clock;
        status_.phase = Phase::Fault;
        return std::nullopt;
    }
    previous_s_ = now_s;
    const bool valid = sample && sample->isValid() && sample->velocity_m_s;
    const double age_s = valid ? now_s - sample->view->stampNs() / ns_per_s : 0.0;
    if (!valid || age_s < 0.0 || age_s > settings_.timeout_s) {
        revoke();
        last_.reset();
        status_.phase = Phase::WaitInput;
        return std::nullopt;
    }

    // 单控制队列先验收本帧，再推进切换和任务状态。异步异常禁止继续发命令。
    const bool updated = last_ != sample;
    try {
        const auto start = Clock::now();
        opening_ = opening_ || (updated && shortcutOpened(sample, now_s));
        last_ = std::move(sample);
        status_.cycle.reviewed = (updated || refresh_) && static_cast<bool>(status_.executing);
        collect(now_s);
        advance(now_s, updated);
        status_.cycle.safety_ms = elapsedMs(start);
        if (status_.phase == Phase::Fault) {
            return std::nullopt;
        }
        std::optional<State> output;
        auto &active = status_.executing;
        if (active) {
            const double stamp_s = last_->view->stampNs() / ns_per_s;
            if (stamp_s >= active->start_s &&
                (active->evaluate(stamp_s).col(Location) - last_->position_m).norm() > settings_.tracking_m) {
                revoke();
            } else {
                output = active->evaluate(now_s);
                if (now_s >= active->start_s + active->ends_s.back()) {
                    terminal_s_ = active->start_s + active->ends_s.back();
                    status_.channels.clear();
                    proof_map_.reset();
                    active.reset();
                    next_s_ = now_s + settings_.lead_s;
                }
            }
        }
        dispatch(now_s, updated);
        status_.planning = job_.valid();
        return output;
    } catch (const std::exception &) {
        revoke();
        status_.fault = FaultCause::Worker;
        status_.phase = Phase::Fault;
        return std::nullopt;
    }
}

}  // namespace motion_planner::navigation
