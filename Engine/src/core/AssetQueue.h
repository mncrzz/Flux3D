#pragma once
#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <thread>
#include <type_traits>
#include <vector>

namespace Flux {
// Workers own CPU data only. Callers keep a small window of futures, and
// perform OpenGL uploads and cache mutations on the context thread.
class AssetQueue {
    std::mutex lock;
    std::condition_variable wake;
    std::deque<std::function<void()>> work;
    bool stop=false;
    std::vector<std::thread> threads;
    void run(){
        for(;;){
            std::function<void()> job;
            {
                std::unique_lock<std::mutex> hold(lock);
                wake.wait(hold,[&]{return stop || !work.empty();});
                if(stop)return;
                job=std::move(work.front());work.pop_front();
            }
            job();
        }
    }
public:
    explicit AssetQueue(unsigned count=2){
        try{
            for(unsigned i=0;i<count;i++)threads.emplace_back([this]{run();});
        }catch(...){shutdown();throw;}
    }
    void shutdown(){
        {std::lock_guard<std::mutex> guard(lock);stop=true;work.clear();}
        wake.notify_all();
        for(auto& thread:threads)if(thread.joinable())thread.join();
    }
    ~AssetQueue(){shutdown();}
    template<class F> auto enqueue(F fn){
        using Value=std::invoke_result_t<F&>;
        auto task=std::make_shared<std::packaged_task<Value()>>(std::move(fn));
        auto future=task->get_future();
        {std::lock_guard<std::mutex> guard(lock);work.emplace_back([task]{(*task)();});}
        wake.notify_one();return future;
    }
};
} // namespace Flux
