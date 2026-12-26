// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "backend/IDeviceBackend.h"
#include "gentl/Port.h"

namespace rgbd {

class DataStreamModule;

// Buffer announced to a stream. Fields are protected by the stream's queue lock.
class Buffer : public HandleObject {
public:
    enum class State {
        Idle,     // only announced, or delivered to the consumer
        Input,    // in the input pool
        Filling,  // owned by the acquisition thread
        Output,   // in the output queue
    };

    void* streamHandle = nullptr;
    std::uint8_t* data = nullptr;
    std::size_t size = 0;
    void* userPointer = nullptr;
    std::unique_ptr<std::uint8_t[]> owned;  // DSAllocAndAnnounceBuffer only

    State state = State::Idle;
    State afterFill = State::Output;  // changed by a flush during the filling
    bool newData = false;             // `frame` and `sizeFilled` are meaningful
    std::size_t sizeFilled = 0;
    FrameInfo frame;
};

// The "New Buffer" event, the only one implemented by this producer.
class NewBufferEvent : public HandleObject {
public:
    explicit NewBufferEvent(std::weak_ptr<DataStreamModule> stream) : stream_(std::move(stream)) {}
    std::shared_ptr<DataStreamModule> stream() const;

private:
    friend class DataStreamModule;
    const std::weak_ptr<DataStreamModule> stream_;
    // Protected by the stream's queue lock.
    bool registered_ = true;
    std::uint32_t pendingKills_ = 0;
    std::uint64_t fired_ = 0;
};

// Acquisition engine with the mandatory "oldest first" buffer handling mode.
//
// Two locks, taken in this order: ModulePort::mutex_ serializes start, stop and
// close; queueMutex_ protects buffers, counters and event. The acquisition
// thread only takes the second one, so it can be joined while holding the first.
class DataStreamModule : public ModulePort, public std::enable_shared_from_this<DataStreamModule> {
public:
    DataStreamModule(void* parent, std::string id, std::shared_ptr<IDeviceSession> session);
    void close();  // called by the parent

    void* parent() const { return parent_; }

    std::shared_ptr<Buffer> announce(void* data, std::size_t size, void* userPointer);
    std::shared_ptr<Buffer> allocateAndAnnounce(std::size_t size, void* userPointer);
    void revoke(void* buffer, void** data, void** userPointer);
    void queue(void* buffer);
    void flush(GenTL::ACQ_QUEUE_TYPE operation);
    void* bufferAt(std::uint32_t index) const;

    void start(GenTL::ACQ_START_FLAGS flags, std::uint64_t count);
    void stop(GenTL::ACQ_STOP_FLAGS flags);

    void getInfo(GenTL::STREAM_INFO_CMD cmd, const InfoOut& out);
    void getBufferInfo(void* buffer, GenTL::BUFFER_INFO_CMD cmd, const InfoOut& out) const;
    void requireBuffer(void* buffer) const { findBuffer(buffer); }

    std::shared_ptr<NewBufferEvent> registerEvent();
    void unregisterEvent();
    // The functions below throw INVALID_HANDLE if the event was unregistered.
    void eventGetData(NewBufferEvent& event, void* buffer, std::size_t* size, std::uint64_t timeoutMs);
    void eventGetInfo(const NewBufferEvent& event, GenTL::EVENT_INFO_CMD cmd, const InfoOut& out) const;
    void eventFlush(const NewBufferEvent& event);
    void eventKill(NewBufferEvent& event);

private:
    struct Counters {
        std::uint64_t announced = 0, delivered = 0, lost = 0, input = 0, output = 0, started = 0;
        bool grabbing = false;
    };
    Counters counters() const;
    std::size_t payloadSize();

    std::shared_ptr<Buffer> add(std::shared_ptr<Buffer> buffer);
    std::shared_ptr<Buffer> findBuffer(void* handle) const;
    // The functions below require queueMutex_.
    void moveToInput(const std::shared_ptr<Buffer>& buffer);
    void moveToOutput(const std::shared_ptr<Buffer>& buffer);
    void discardOutput();
    void discardInput();

    void acquisitionLoop(std::uint64_t count) noexcept;
    void acquire(std::uint64_t count);
    void fill(const std::shared_ptr<Buffer>& buffer, const FrameInfo& frame);
    void joinAcquisition();

    void* const parent_;
    const std::string id_;
    const std::shared_ptr<IDeviceSession> session_;

    bool started_ = false;  // between start and stop, protected by mutex_
    std::thread thread_;

    mutable std::mutex queueMutex_;
    std::condition_variable outputChanged_;  // also signals kills and unregistration
    std::condition_variable fillDone_;
    std::vector<std::shared_ptr<Buffer>> announced_;
    std::deque<std::shared_ptr<Buffer>> input_;
    std::deque<std::shared_ptr<Buffer>> output_;
    std::shared_ptr<NewBufferEvent> event_;
    bool streamClosed_ = false;
    bool stopRequested_ = false;
    bool grabbing_ = false;
    bool filling_ = false;
    std::string failure_;  // why the acquisition ended by itself, until it is stopped
    std::uint64_t delivered_ = 0;  // since the last start
    std::uint64_t lost_ = 0;
    std::uint64_t startedFrames_ = 0;
};

}  // namespace rgbd
