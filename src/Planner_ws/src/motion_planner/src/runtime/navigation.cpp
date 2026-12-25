#include "runtime/navigation.hpp"
#include <stdexcept>

namespace motion_planner::navigation {

Navigation::Navigation(Settings settings) : settings_(std::move(settings)) {
    if (!settings_.isValid()) {
        throw std::invalid_argument("invalid navigation options");
    }
}

void Navigation::invalidate() {
    discard_job_ = job_.valid();
    status_.scheduled.reset();
    inside_s_.reset();
    next_s_ = 0.0;
}

void Navigation::setGoal(const Position &goal_m) {
    if (!goal_m.allFinite() || (status_.goal_m && *status_.goal_m == goal_m)) {
        return;
    }
    ++status_.generation;
    invalidate();
    status_.goal_m = goal_m;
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
    inside_s_.reset();
}

void Navigation::start(double now_s) {
    Request request;
    request.sample = last_;
    request.goal_m = *status_.goal_m;
    request.generation = status_.generation;
    request.parent = status_.sequence;
    request.switch_s = now_s + settings_.lead_s;
    const auto lead = std::chrono::duration<double>(settings_.lead_s);
    request.deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(lead);

    // 在旧轨未来状态接续。没有旧轨时必须已有静止反馈。
    if (status_.executing) {
        request.head = status_.executing->evaluate(request.switch_s);
    } else {
        request.head.col(Location) = last_->position_m;
    }
    next_s_ = now_s + settings_.replan_s;
    discard_job_ = false;
    job_ = std::async(std::launch::async, plan, request, settings_);
}

void Navigation::collect(double now_s) {
    if (!job_.valid() || job_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        return;
    }
    const Result result = job_.get();
    if (discard_job_) {
        return;
    }
    status_.last = result.outcome;
    status_.plan_ms = result.elapsed_ms;
    const auto &candidate = result.flight;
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
    if (candidate->review(*last_->view, settings_, now_s) != Verdict::Clear) {
        ++status_.rejected;
        status_.last = Outcome::Unverified;
        return;
    }
    status_.scheduled = candidate;
}

void Navigation::advance(double now_s, bool updated) {
    auto &active = status_.executing;
    auto &next = status_.scheduled;

    // 旧版本不会自动失效。碰撞或缺证时停止理想跟踪，不再沿失效轨迹推进。
    const bool needs_stop = updated && active &&
                            active->review(*last_->view, settings_, now_s) != Verdict::Clear;
    if (needs_stop) {
        Request stop;
        stop.sample = last_;
        stop.switch_s = now_s;
        stop.generation = status_.generation;
        stop.parent = status_.sequence;
        stop.head = active->evaluate(now_s);
        next = brake(stop, settings_);
        if (!next) {
            revoke();
            return;
        }
    }
    if (updated && next && next->review(*last_->view, settings_, now_s) != Verdict::Clear) {
        next.reset();
        ++status_.rejected;
        if (needs_stop) {
            revoke();
        }
    }
    if (!next || now_s < next->start_s) {
        return;
    }

    // 精确比较同一时刻的四阶状态。初次起飞再次确认测量位置和静止条件。
    if (active) {
        const State difference = active->evaluate(next->start_s) - next->evaluate(next->start_s);
        const double error = difference.cwiseAbs().maxCoeff();
        constexpr double join_tolerance = 1e-7;
        if (!difference.allFinite() || error > join_tolerance) {
            next.reset();
            ++status_.rejected;
            // 停车接续失败时，旧轨已经失效，禁止再下发其参考状态。
            if (needs_stop) {
                revoke();
            }
            return;
        }
        status_.join_error = std::max(status_.join_error, error);
        ++status_.joins;
    } else if ((last_->position_m - next->route.guide_m.front()).norm() > settings_.tolerance_m ||
               last_->velocity_m_s->norm() > settings_.tolerance_m_s) {
        next.reset();
        ++status_.rejected;
        return;
    }
    if (next->braking) {
        ++status_.brakes;
        next_s_ = now_s;
    }
    if (next->route.expanded > 0) {
        ++status_.searches;
    }
    active = std::move(next);
    ++status_.sequence;
}

void Navigation::dispatch(double now_s) {
    const auto &active = status_.executing;
    const bool stopped = last_->velocity_m_s->norm() <= settings_.tolerance_m_s;
    if (!status_.goal_m || paused_) {
        status_.phase = paused_ ? Phase::Paused : Phase::WaitGoal;
        if (active || !stopped) {
            status_.phase = Phase::Stopping;
        }
        return;
    }

    // 到达只能由多帧真实里程计证明，重复读取同一帧不能推进驻留时长。
    const bool near = (last_->position_m - *status_.goal_m).norm() <= settings_.tolerance_m;
    if (!active && stopped && near) {
        const double measured_s = last_->view->stampNs() / ns_per_s;
        inside_s_ = inside_s_.value_or(measured_s);
        status_.phase = measured_s - *inside_s_ >= settings_.settle_s ? Phase::Arrived : Phase::Settling;
        status_.scheduled.reset();
        return;
    }
    inside_s_.reset();
    const bool connected = active && active->generation == status_.generation && active->route.final;
    const bool can_join = active && now_s + settings_.lead_s < active->start_s + active->ends_s.back();
    if (!connected && !job_.valid() && !status_.scheduled && now_s >= next_s_ &&
        (can_join || (!active && stopped))) {
        start(now_s);
    }
    status_.phase = Phase::Recovery;
    if (active) {
        status_.phase = active->braking ? Phase::Stopping : Phase::Executing;
    } else if (job_.valid() || status_.scheduled) {
        status_.phase = Phase::Planning;
    }
}

std::optional<State> Navigation::tick(Sample sample, double now_s) {
    if (status_.phase == Phase::Fault || !std::isfinite(now_s) || now_s < previous_s_) {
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
    last_ = std::move(sample);
    try {
        collect(now_s);
        advance(now_s, updated);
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
                    active.reset();
                    next_s_ = now_s + settings_.lead_s;
                }
            }
        }
        dispatch(now_s);
        status_.planning = job_.valid();
        return output;
    } catch (const std::exception &) {
        revoke();
        status_.phase = Phase::Fault;
        return std::nullopt;
    }
}

}  // namespace motion_planner::navigation
