#include "Commandpilotaui/parallel/executor.hpp"
#include <iostream>
#include <vector>
#include <chrono>

using namespace Commandpilotaui::parallel;

int main() {
    ParallelExecutor executor(4);
    
    std::vector<int> data(1000000);
    std::iota(data.begin(), data.end(), 0);
    
    auto start = std::chrono::high_resolution_clock::now();
    
    executor.for_each(data.begin(), data.end(), [](int& x) {
        x = x * x;
    });
    
    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    
    std::cout << "Parallel for_each completed in " << duration.count() << " ms" << std::endl;
    std::cout << "First 5 results: ";
    for (int i = 0; i < 5; ++i) {
        std::cout << data[i] << " ";
    }
    std::cout << std::endl;
    
    start = std::chrono::high_resolution_clock::now();
    long long sum = executor.reduce(data.begin(), data.end(), 0LL,
        [](long long acc, int x) { return acc + x; });
    end = std::chrono::high_resolution_clock::now();
    duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
    
    std::cout << "Parallel reduce completed in " << duration.count() << " ms" << std::endl;
    std::cout << "Sum of all squares: " << sum << std::endl;
    
    return 0;
}
