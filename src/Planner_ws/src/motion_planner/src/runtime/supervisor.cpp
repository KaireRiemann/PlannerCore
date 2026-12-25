#include "runtime/supervisor.hpp"
#include "frontend/preview.hpp"

#include <stdexcept>

namespace motion_planner {

Supervisor::Supervisor(Options options, PreviewTask task) : options_(options), task_(std::move(task)) {
    if (!task_) {
        task_ = [](const PlanningContext &context) {
            return PreviewDecision{checkPreview(context), nullptr};
        };
    }
    if (!options_.isValid()) {
        throw std::invalid_argument("invalid planning options");
    }
}

void Supervisor::invalidate() {
    trajectory_.reset();
    result_.reset();
}

bool Supervisor::accept(MapSample sample, Clock::time_point received) {
    if (!sample.isValid()) {
        return false;
    }
    auto next = std::make_shared<const MapSample>(std::move(sample));

    // 一个运行实例固定一个世界坐标版本。拒绝跨地图混用任务。
    std::lock_guard<std::mutex> lock(mutex_);
    if (sample_) {
        const bool same_world = next->map_id == sample_->map_id && next->frame_id == sample_->frame_id;
        const bool newer = next->view->revision() > sample_->view->revision() &&
                           next->view->stampNs() > sample_->view->stampNs();
        if (!same_world || !newer || received < received_) {
            return false;
        }
    }

    // 仅交换所有权，不在写线程计算几何，也不在锁内释放旧地图。
    sample_.swap(next);
    received_ = received;
    invalidate();
    return true;
}

bool Supervisor::setGoal(const Position &goal_m, const std::string &frame_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fault_ || !sample_ || frame_id != sample_->frame_id || !goal_m.allFinite()) {
        return false;
    }

    // 已在计算的旧目标允许自然结束，回收时校验世代。
    ++generation_;
    goal_m_ = goal_m;
    invalidate();
    return true;
}

void Supervisor::cancel() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++generation_;
    goal_m_.reset();
    invalidate();
}

void Supervisor::setPaused(bool paused) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (paused_ != paused) {
        paused_ = paused;
        ++generation_;
        invalidate();
    }
}

bool Supervisor::fresh(std::uint64_t now_ns, Clock::time_point now) const {
    if (!sample_ || now_ns < sample_->view->stampNs() || now < received_) {
        return false;
    }
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(now - received_);
    return now_ns - sample_->view->stampNs() <= options_.map_timeout_ns &&
           static_cast<std::uint64_t>(elapsed.count()) <= options_.map_timeout_ns;
}

void Supervisor::collect() {
    using namespace std::chrono_literals;
    if (!job_.valid() || job_.wait_for(0s) != std::future_status::ready) {
        return;
    }

    // 旧结果只能被回收，禁止用旧视图结果覆盖最新版本。
    const bool current = running_->generation == generation_ && running_->sample == sample_;
    running_.reset();
    const auto decision = job_.get();
    if (!current) {
        return;
    }

    // 几何未知与确认受阻分开上报，均不能显示可用预览。
    switch (decision.verdict) {
        case mapping::planning::Verdict::Clear:
            if (decision.trajectory && !decision.trajectory->isValid()) {
                result_ = Phase::Unverified;
                break;
            }
            trajectory_ = decision.trajectory;
            result_ = Phase::Preview;
            break;
        case mapping::planning::Verdict::Blocked:
            result_ = Phase::Blocked;
            break;
        case mapping::planning::Verdict::Indeterminate:
            result_ = Phase::Unverified;
            break;
    }
}

Report Supervisor::tick(std::uint64_t now_ns, Clock::time_point now) {
    std::lock_guard<std::mutex> lock(mutex_);
    Report report{Phase::WaitInput, generation_, sample_, goal_m_};
    try {
        collect();
        if (fault_) {
            report.phase = Phase::Fault;
            return report;
        }
        if (!fresh(now_ns, now)) {
            invalidate();
            return report;
        }

        // 无有效作业时按任务和暂停状态收敛，保留暂停期间的新目标。
        if (paused_ || !goal_m_) {
            report.phase = paused_ ? Phase::Paused : Phase::Idle;
            return report;
        }

        // 不积压旧版本作业。工作线程只持有值副本，不引用监督器。
        if (!result_ && !job_.valid()) {
            running_ = PlanningContext{sample_, *goal_m_, generation_, options_};
            job_ = std::async(std::launch::async, task_, *running_);
        }
        report.phase = result_.value_or(Phase::Checking);
        report.trajectory = trajectory_;
    } catch (const std::exception &) {
        fault_ = true;
        report.phase = Phase::Fault;
    }
    return report;
}

} // namespace motion_planner
