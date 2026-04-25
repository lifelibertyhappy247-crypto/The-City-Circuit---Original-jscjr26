#include "Commandpilotaui/parallel/executor.hpp"
#include <thread>

namespace Commandpilotaui::parallel {

void TaskQueue::push(Task task) {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.push(task);
}

Task TaskQueue::pop() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.empty()) throw std::runtime_error("Queue is empty");
    Task task = queue_.front();
    queue_.pop();
    return task;
}

bool TaskQueue::empty() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.empty();
}

size_t TaskQueue::size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
}

ThreadPool::ThreadPool(size_t num_threads) {
    if (num_threads == 0) {
        num_threads = std::thread::hardware_concurrency();
        if (num_threads == 0) num_threads = 4;
    }
    
    for (size_t i = 0; i < num_threads; ++i) {
        workers_.emplace_back([this]() { worker_thread(); });
    }
}

ThreadPool::~ThreadPool() {
    stop_ = true;
    for (auto& worker : workers_) {
        if (worker.joinable()) worker.join();
    }
}

void ThreadPool::worker_thread() {
    while (!stop_) {
        try {
            if (!queue_.empty()) {
                Task task = queue_.pop();
                ++active_tasks_;
                task();
                --active_tasks_;
                cv_.notify_all();
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        } catch (...) {
        }
    }
}

void ThreadPool::wait_all() {
    std::unique_lock<std::mutex> lock(active_mutex_);
    cv_.wait(lock, [this]() { return active_tasks_ == 0 && queue_.empty(); });
}

size_t ThreadPool::active_tasks() const {
    return active_tasks_.load();
}

ParallelExecutor::ParallelExecutor(size_t num_threads)
    : thread_pool_(num_threads) {}

}  // namespace Commandpilotaui::parallel
