#include "runtime/ciri.hpp"
#include <cstdlib>
#include <iostream>

/** @brief 显式接入 CIRI 构造器，与同轮原生结果配对。
 * @param argc 程序名及扫描文件。
 * @param argv 调用期借用的非空参数表。
 * @return 完成返回零，参数或回放失败返回非零。
 */
int main(int argc, char **argv) {
    constexpr int scan_index = 1;
    if (argc != scan_index + 1) {
        std::cerr << "usage: forest_compare SCANS\n";
        return EXIT_FAILURE;
    }
    return forest::runExperiment(argv[scan_index], forest::Experiment::Compare, forest::addControl);
}
