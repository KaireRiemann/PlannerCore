#include "runtime/experiment.hpp"
#include <cstdlib>
#include <iostream>

/** @brief 独立运行原生规划或同场等预算消融。
 * @param argc 程序名、路径及可选的限次开关。
 * @param argv 调用期借用的非空参数表。
 * @return 完成返回零，参数或回放失败返回非零。
 */
int main(int argc, char **argv) {
    constexpr int scan_index = 1;
    constexpr int option_index = 2;
    auto experiment = forest::Experiment::Native;
    if (argc == option_index + 1 && std::string(argv[option_index]) == "--budget") {
        experiment = forest::Experiment::Fixed;
    } else if (argc != option_index) {
        std::cerr << "usage: forest_native SCANS [--budget]\n";
        return EXIT_FAILURE;
    }
    return forest::runExperiment(argv[scan_index], experiment, {});
}
