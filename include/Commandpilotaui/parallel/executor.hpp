#pragma once

#include <thread>
#include <queue>
#include <vector>
#include <memory>
#include <mutex>
#include <condition_variable>
#include <future>
#include <functional>
#include <atomic>

namespace Commandpilotaui::parallel {

using Task = std::function<void()>;

/**
 * Thread-safe task queue for work distribution
 */
class TaskQueue {
public:
    void push(Task task);
    Task pop();
    bool empty() const;
    size_t size() const;
    
private:
    mutable std::mutex mutex_;
    std::queue<Task> queue_;
};

/**
 * Thread pool for parallel task execution
 */
class ThreadPool {
public:
    explicit ThreadPool(size_t num_threads = 0);
    ~ThreadPool();
    
    template<typename Func, typename... Args>
    auto enqueue(Func&& f, Args&&... args) -> std::future<std::invoke_result_t<Func, Args...>> {
        using return_type = std::invoke_result_t<Func, Args...>;
        auto task = std::make_shared<std::packaged_task<return_type()>>(
            std::bind(std::forward<Func>(f), std::forward<Args>(args)...)
        );
        std::future<return_type> res = task->get_future();
        queue_.push([task]() { (*task)(); });
        return res;
    }
    
    void wait_all();
    size_t active_tasks() const;
    size_t thread_count() const { return workers_.size(); }
    
private:
    std::vector<std::thread> workers_;
    TaskQueue queue_;
    std::atomic<bool> stop_ = false;
    std::atomic<size_t> active_tasks_ = 0;
    std::condition_variable cv_;
    mutable std::mutex active_mutex_;
    
    void worker_thread();
};

/**
 * Parallel executor for common patterns
 */
class ParallelExecutor {
public:
    explicit ParallelExecutor(size_t num_threads = 0);
    
    // Parallel for-each loop
    template<typename Iterator, typename Func>
    void for_each(Iterator begin, Iterator end, Func&& func) {
        size_t range_size = std::distance(begin, end);
        if (range_size == 0) return;
        
        size_t chunk_size = std::max(size_t(1), range_size / thread_pool_.thread_count());
        std::vector<std::future<void>> futures;
        
        for (auto it = begin; it != end; std::advance(it, chunk_size)) {
            auto chunk_end = std::next(it, std::min(chunk_size, size_t(std::distance(it, end))));
            futures.push_back(thread_pool_.enqueue([it, chunk_end, &func]() {
                std::for_each(it, chunk_end, func);
            }));
        }
        
        for (auto& f : futures) f.get();
    }
    
    // Parallel reduce
    template<typename Iterator, typename T, typename BinOp>
    T reduce(Iterator begin, Iterator end, T init, BinOp&& op) {
        std::vector<std::future<T>> futures;
        size_t range_size = std::distance(begin, end);
        if (range_size == 0) return init;
        
        size_t chunk_size = std::max(size_t(1), range_size / thread_pool_.thread_count());
        
        for (auto it = begin; it != end; std::advance(it, chunk_size)) {
            auto chunk_end = std::next(it, std::min(chunk_size, size_t(std::distance(it, end))));
            futures.push_back(thread_pool_.enqueue([it, chunk_end, init, &op]() -> T {
                T result = init;
                for (auto i = it; i != chunk_end; ++i) {
                    result = op(result, *i);
                }
                return result;
            }));
        }
        
        T result = init;
        for (auto& f : futures) {
            result = op(result, f.get());
        }
        return result;
    }
    
private:
    ThreadPool thread_pool_;
};

}  // namespace Commandpilotaui::parallel
