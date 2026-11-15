#ifndef ORDERED_BAG_ENCODER_HPP
#define ORDERED_BAG_ENCODER_HPP

#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <exception>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace zed_nodelets
{
/*! \brief Encodes images on a few worker threads and runs their bag writes on one thread, in submission order.
 *
 * The grab thread submits one job per output image: encode() runs on a worker (JPEG/PNG compression) and returns
 * the write to do; the writes run on a single writer thread strictly in the order the jobs were submitted, so every
 * bag receives the same message sequence as an inline encode-and-write would give. At most max_pending jobs are
 * queued or encoded but not yet written: submit() blocks beyond that, which bounds memory. A job that throws aborts
 * the process (as the same exception thrown inline in the grab thread would), so a bag never silently lacks a frame.
 */
class OrderedBagEncoder
{
public:
  using Write = std::function<void()>;
  using Encode = std::function<Write()>;

  OrderedBagEncoder(size_t workers, size_t max_pending) : mMaxPending(max_pending < 1 ? 1 : max_pending)
  {
    for (size_t i = 0; i < (workers < 1 ? 1 : workers); ++i)
    {
      mWorkers.emplace_back(&OrderedBagEncoder::encodeLoop, this);
    }
    mWriter = std::thread(&OrderedBagEncoder::writeLoop, this);
  }

  ~OrderedBagEncoder()
  {
    finish();
  }

  OrderedBagEncoder(const OrderedBagEncoder&) = delete;
  OrderedBagEncoder& operator=(const OrderedBagEncoder&) = delete;

  void submit(Encode encode)
  {
    auto job = std::make_shared<Job>();
    job->encode = std::move(encode);
    std::unique_lock<std::mutex> lock(mMutex);
    mSpace.wait(lock, [this] { return mPending < mMaxPending || mStopping; });
    if (mStopping)
    {
      std::cerr << "OrderedBagEncoder: job submitted after finish(); aborting" << std::endl;
      std::abort();
    }
    ++mPending;
    mTodo.push_back(job);
    mOrder.push_back(job);
    mWork.notify_one();
  }

  /*! \brief Waits until every submitted job is written, then stops the threads. Safe to call more than once. */
  void finish()
  {
    {
      std::lock_guard<std::mutex> lock(mMutex);
      if (mStopping && mWorkers.empty() && !mWriter.joinable())
      {
        return;
      }
      mStopping = true;
    }
    mWork.notify_all();
    mDone.notify_all();
    for (auto& worker : mWorkers)
    {
      if (worker.joinable())
      {
        worker.join();
      }
    }
    if (mWriter.joinable())
    {
      mWriter.join();
    }
    std::lock_guard<std::mutex> lock(mMutex);
    mWorkers.clear();
  }

  /*! \brief Jobs written so far. */
  size_t written() const
  {
    std::lock_guard<std::mutex> lock(mMutex);
    return mWritten;
  }

private:
  struct Job
  {
    Encode encode;
    Write write;
    bool encoded = false;
    std::exception_ptr error;
  };

  void encodeLoop()
  {
    for (;;)
    {
      std::shared_ptr<Job> job;
      {
        std::unique_lock<std::mutex> lock(mMutex);
        mWork.wait(lock, [this] { return !mTodo.empty() || mStopping; });
        if (mTodo.empty())
        {
          return;  // stopping and nothing left to encode
        }
        job = mTodo.front();
        mTodo.pop_front();
      }
      Write write;
      std::exception_ptr error;
      try
      {
        write = job->encode();
      }
      catch (...)
      {
        error = std::current_exception();
      }
      {
        std::lock_guard<std::mutex> lock(mMutex);
        job->write = std::move(write);
        job->error = error;
        job->encode = nullptr;  // release the source image as soon as it is encoded
        job->encoded = true;
      }
      mDone.notify_all();
    }
  }

  void writeLoop()
  {
    for (;;)
    {
      std::shared_ptr<Job> job;
      {
        std::unique_lock<std::mutex> lock(mMutex);
        mDone.wait(lock, [this] { return (!mOrder.empty() && mOrder.front()->encoded) || (mStopping && mOrder.empty()); });
        if (mOrder.empty())
        {
          return;  // stopping and everything written
        }
        job = mOrder.front();
        mOrder.pop_front();
      }
      try
      {
        if (job->error)
        {
          std::rethrow_exception(job->error);
        }
        if (job->write)
        {
          job->write();
        }
      }
      catch (const std::exception& e)
      {
        std::cerr << "OrderedBagEncoder: encoding or writing a bag message failed: " << e.what() << "; aborting"
                  << std::endl;
        std::abort();
      }
      catch (...)
      {
        std::cerr << "OrderedBagEncoder: encoding or writing a bag message failed; aborting" << std::endl;
        std::abort();
      }
      {
        std::lock_guard<std::mutex> lock(mMutex);
        --mPending;
        ++mWritten;
      }
      mSpace.notify_all();
    }
  }

  const size_t mMaxPending;
  mutable std::mutex mMutex;
  std::condition_variable mWork;   // encode jobs available (or stopping)
  std::condition_variable mDone;   // a job finished encoding (or stopping)
  std::condition_variable mSpace;  // a job was written
  std::deque<std::shared_ptr<Job>> mTodo;   // waiting for a worker
  std::deque<std::shared_ptr<Job>> mOrder;  // submitted, not yet written, in submission order
  size_t mPending = 0;
  size_t mWritten = 0;
  bool mStopping = false;
  std::vector<std::thread> mWorkers;
  std::thread mWriter;
};

}  // namespace zed_nodelets

#endif  // ORDERED_BAG_ENCODER_HPP
