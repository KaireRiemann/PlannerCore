#pragma once

namespace forest {
enum class ProofMode { Reference, Hierarchy, Reuse };

struct ProofStats {
    int sampled_rejections = 0;
    int reused = 0;
    int convex = 0;
    int recursive = 0;
    int violations = 0;
    int unresolved = 0;
    int leaves = 0;
    int deferred = 0;
    int replayed = 0;

    /** @brief 核对段证书及整轨延迟队列计数。
     * @return 失败段、回放数均在对应试验次数内时为真。
     */
    bool isValid() const {
        return sampled_rejections >= 0 && reused >= 0 && convex >= 0 && violations >= 0
            && unresolved >= 0 && violations + unresolved <= recursive && leaves >= 0
            && replayed >= 0 && replayed <= deferred;
    }
};
}
