// SPDX-License-Identifier: Apache-2.0
#include "gentl/DataStreamModule.h"

#include <algorithm>
#include <chrono>

#include "backend/DeviceRegisters.h"
#include "gentl/Library.h"

namespace rgbd {

using namespace GenTL;

namespace {
constexpr std::size_t kMinBuffers = 1;
// Upper bound to the time DSStopAcquisition waits for an idle camera.
constexpr std::chrono::milliseconds kFramePollTime{20};
}  // namespace

std::shared_ptr<DataStreamModule> NewBufferEvent::stream() const {
    auto stream = stream_.lock();
    if (!stream) throw GenTLError(GC_ERR_INVALID_HANDLE, "the stream is closed");
    return stream;
}

DataStreamModule::DataStreamModule(void* parent, std::string id,
                                   std::shared_ptr<IDeviceSession> session)
    : ModulePort({id, kProducerVendor, kProducerModel, kProducerVersion, TLDataStreamModuleName,
                  "StreamPort"},
                 k_datastream_xml),
      parent_(parent),
      id_(std::move(id)),
      session_(std::move(session)) {
    // Addresses must match xml/datastream.xml.
    registers_.addString(0x100, [this] { return id_; });
    registers_.addU64(0x1000, [this] { return counters().announced; });
    registers_.addU64(0x1008, [] { return static_cast<std::uint64_t>(kMinBuffers); });
    registers_.addU64(0x1010, [this] { return counters().delivered; });
    registers_.addU64(0x1018, [this] { return counters().lost; });
    registers_.addU64(0x1020, [this] { return counters().input; });
    registers_.addU64(0x1028, [this] { return counters().output; });
    registers_.addU64(0x1030, [this] { return counters().started; });
    registers_.addU32(0x1080, [this] { return counters().grabbing ? 1u : 0u; });
}

void DataStreamModule::close() {
    std::lock_guard<std::recursive_mutex> control(mutex_);
    closed_ = true;
    if (started_) joinAcquisition();
    {
        std::lock_guard<std::mutex> lock(queueMutex_);
        streamClosed_ = true;
        if (event_) {
            event_->registered_ = false;
            handles().remove(event_->handle());
            event_.reset();
        }
        outputChanged_.notify_all();
        for (const auto& buffer : announced_) handles().remove(buffer->handle());
        input_.clear();
        output_.clear();
        announced_.clear();
    }
    handles().remove(handle());
}

// --- Buffers ---------------------------------------------------------------

std::shared_ptr<Buffer> DataStreamModule::add(std::shared_ptr<Buffer> buffer) {
    std::lock_guard<std::mutex> lock(queueMutex_);
    if (streamClosed_) throw GenTLError(GC_ERR_INVALID_HANDLE, "the stream is closed");
    for (const auto& other : announced_)
        if (other->data == buffer->data)
            throw GenTLError(GC_ERR_RESOURCE_IN_USE, "the buffer is already announced");
    buffer->streamHandle = handle();
    announced_.push_back(buffer);
    handles().add(buffer);
    return buffer;
}

std::shared_ptr<Buffer> DataStreamModule::announce(void* data, std::size_t size, void* userPointer) {
    if (size == 0) throw GenTLError(GC_ERR_INVALID_PARAMETER, "empty buffer");
    auto buffer = std::make_shared<Buffer>();
    buffer->data = static_cast<std::uint8_t*>(data);
    buffer->size = size;
    buffer->userPointer = userPointer;
    return add(std::move(buffer));
}

std::shared_ptr<Buffer> DataStreamModule::allocateAndAnnounce(std::size_t size, void* userPointer) {
    if (size == 0) throw GenTLError(GC_ERR_INVALID_PARAMETER, "empty buffer");
    auto buffer = std::make_shared<Buffer>();
    buffer->owned = std::make_unique<std::uint8_t[]>(size);
    buffer->data = buffer->owned.get();
    buffer->size = size;
    buffer->userPointer = userPointer;
    return add(std::move(buffer));
}

std::shared_ptr<Buffer> DataStreamModule::findBuffer(void* bufferHandle) const {
    auto buffer = handles().get<Buffer>(bufferHandle);
    if (buffer->streamHandle != handle())
        throw GenTLError(GC_ERR_INVALID_HANDLE, "the buffer belongs to another stream");
    return buffer;
}

void DataStreamModule::revoke(void* bufferHandle, void** data, void** userPointer) {
    const auto buffer = findBuffer(bufferHandle);
    std::lock_guard<std::mutex> lock(queueMutex_);
    if (buffer->state != Buffer::State::Idle) throw GenTLError(GC_ERR_BUSY, "the buffer is queued");
    const auto it = std::find(announced_.begin(), announced_.end(), buffer);
    if (it == announced_.end()) throw GenTLError(GC_ERR_INVALID_HANDLE, "the buffer was revoked");
    announced_.erase(it);
    handles().remove(bufferHandle);
    if (data) *data = buffer->owned ? nullptr : buffer->data;
    if (userPointer) *userPointer = buffer->userPointer;
}

void DataStreamModule::queue(void* bufferHandle) {
    const auto buffer = findBuffer(bufferHandle);
    std::lock_guard<std::mutex> lock(queueMutex_);
    if (buffer->state != Buffer::State::Idle)
        throw GenTLError(GC_ERR_RESOURCE_IN_USE, "the buffer is already queued");
    if (std::find(announced_.begin(), announced_.end(), buffer) == announced_.end())
        throw GenTLError(GC_ERR_INVALID_HANDLE, "the buffer was revoked");
    moveToInput(buffer);
}

void* DataStreamModule::bufferAt(std::uint32_t index) const {
    std::lock_guard<std::mutex> lock(queueMutex_);
    if (index >= announced_.size()) throw GenTLError(GC_ERR_INVALID_INDEX, "buffer index");
    return announced_[index]->handle();
}

void DataStreamModule::moveToInput(const std::shared_ptr<Buffer>& buffer) {
    input_.push_back(buffer);
    buffer->state = Buffer::State::Input;
    buffer->newData = false;
    buffer->sizeFilled = 0;
}

void DataStreamModule::moveToOutput(const std::shared_ptr<Buffer>& buffer) {
    output_.push_back(buffer);
    buffer->state = Buffer::State::Output;
    if (event_) ++event_->fired_;
    outputChanged_.notify_one();
}

void DataStreamModule::discardOutput() {
    for (const auto& buffer : output_) buffer->state = Buffer::State::Idle;
    output_.clear();
}

void DataStreamModule::discardInput() {
    for (const auto& buffer : input_) buffer->state = Buffer::State::Idle;
    input_.clear();
}

void DataStreamModule::flush(ACQ_QUEUE_TYPE operation) {
    std::unique_lock<std::mutex> lock(queueMutex_);
    // Redirects the buffer being filled, then waits until nobody writes into it:
    // the consumer may free the memory as soon as this function returns.
    const auto settleFilling = [&](Buffer::State destination) {
        for (const auto& buffer : announced_)
            if (buffer->state == Buffer::State::Filling) buffer->afterFill = destination;
        fillDone_.wait(lock, [this] { return !filling_; });
    };
    switch (operation) {
        case ACQ_QUEUE_INPUT_TO_OUTPUT:
            while (!input_.empty()) {
                const auto buffer = input_.front();
                input_.pop_front();
                moveToOutput(buffer);
            }
            break;
        case ACQ_QUEUE_OUTPUT_DISCARD:
            discardOutput();
            break;
        case ACQ_QUEUE_ALL_TO_INPUT:
            settleFilling(Buffer::State::Input);
            discardOutput();
            discardInput();
            for (const auto& buffer : announced_)
                if (buffer->state == Buffer::State::Idle) moveToInput(buffer);
            break;
        case ACQ_QUEUE_UNQUEUED_TO_INPUT:
            for (const auto& buffer : announced_)
                if (buffer->state == Buffer::State::Idle) moveToInput(buffer);
            break;
        case ACQ_QUEUE_ALL_DISCARD:
            // Empty the pool first, so that no other filling can begin.
            discardInput();
            settleFilling(Buffer::State::Idle);
            discardOutput();
            break;
        default:
            throw GenTLError(GC_ERR_NOT_IMPLEMENTED, "flush operation not implemented");
    }
}

// --- Acquisition -----------------------------------------------------------

std::size_t DataStreamModule::payloadSize() {
    std::uint8_t raw[4];
    session_->readRegisters(reg::kPayloadSize, raw, sizeof(raw));
    return raw[0] | (static_cast<std::size_t>(raw[1]) << 8) | (static_cast<std::size_t>(raw[2]) << 16) |
           (static_cast<std::size_t>(raw[3]) << 24);
}

void DataStreamModule::start(ACQ_START_FLAGS flags, std::uint64_t count) {
    if (flags != ACQ_START_FLAGS_DEFAULT)
        throw GenTLError(GC_ERR_NOT_IMPLEMENTED, "start flags not implemented");
    if (count == 0) throw GenTLError(GC_ERR_INVALID_PARAMETER, "iNumToAcquire is 0");

    std::lock_guard<std::recursive_mutex> control(mutex_);
    if (closed_) throw GenTLError(GC_ERR_INVALID_HANDLE, "the stream is closed");
    if (started_) throw GenTLError(GC_ERR_RESOURCE_IN_USE, "the acquisition is already active");
    const std::size_t required = payloadSize();
    {
        std::lock_guard<std::mutex> lock(queueMutex_);
        if (announced_.size() < kMinBuffers)
            throw GenTLError(GC_ERR_INVALID_BUFFER, "not enough announced buffers");
        for (const auto& buffer : announced_)
            if (buffer->size < required)
                throw GenTLError(GC_ERR_BUFFER_TOO_SMALL, "an announced buffer is too small");
    }
    session_->startStream();
    {
        std::lock_guard<std::mutex> lock(queueMutex_);
        stopRequested_ = false;
        grabbing_ = true;
        delivered_ = 0;
    }
    try {
        thread_ = std::thread(&DataStreamModule::acquisitionLoop, this, count);
    } catch (...) {
        {
            std::lock_guard<std::mutex> lock(queueMutex_);
            grabbing_ = false;
        }
        session_->stopStream();
        throw;
    }
    started_ = true;
}

void DataStreamModule::stop(ACQ_STOP_FLAGS flags) {
    // The frame being received, if any, is always completed: there are no
    // partially filled buffers to return with ACQ_STOP_FLAGS_KILL.
    if (flags != ACQ_STOP_FLAGS_DEFAULT && flags != ACQ_STOP_FLAGS_KILL)
        throw GenTLError(GC_ERR_NOT_IMPLEMENTED, "stop flags not implemented");
    std::lock_guard<std::recursive_mutex> control(mutex_);
    if (!started_) throw GenTLError(GC_ERR_RESOURCE_IN_USE, "the acquisition is not active");
    joinAcquisition();
}

void DataStreamModule::joinAcquisition() {
    {
        std::lock_guard<std::mutex> lock(queueMutex_);
        stopRequested_ = true;
    }
    thread_.join();
    started_ = false;
    {
        std::lock_guard<std::mutex> lock(queueMutex_);
        failure_.clear();
    }
    session_->stopStream();
}

void DataStreamModule::acquisitionLoop(std::uint64_t count) noexcept {
    std::string failure;
    try {
        acquire(count);
    } catch (const std::exception& error) {
        // Connection lost or similar: once the frames already received are
        // delivered, the consumer gets an error instead of endless timeouts.
        failure = error.what();
    }
    std::lock_guard<std::mutex> lock(queueMutex_);
    grabbing_ = false;
    if (!failure.empty()) {
        failure_ = std::move(failure);
        outputChanged_.notify_all();
    }
}

void DataStreamModule::acquire(std::uint64_t count) {
    for (;;) {
        {
            std::lock_guard<std::mutex> lock(queueMutex_);
            if (stopRequested_ || delivered_ >= count) return;
        }
        FrameInfo frame;
        if (!session_->waitFrame(frame, kFramePollTime)) continue;

        std::shared_ptr<Buffer> buffer;
        {
            std::lock_guard<std::mutex> lock(queueMutex_);
            if (input_.empty()) {
                ++lost_;
            } else {
                buffer = input_.front();
                input_.pop_front();
                buffer->state = Buffer::State::Filling;
                buffer->afterFill = Buffer::State::Output;
                filling_ = true;
                ++startedFrames_;
            }
        }
        if (buffer)
            fill(buffer, frame);
        else
            session_->skipPayload();
    }
}

void DataStreamModule::fill(const std::shared_ptr<Buffer>& buffer, const FrameInfo& frame) {
    std::size_t stored = 0;
    std::exception_ptr failure;
    try {
        stored = session_->readPayload(buffer->data, buffer->size);
    } catch (...) {
        failure = std::current_exception();  // the buffer is delivered as incomplete
    }
    {
        std::lock_guard<std::mutex> lock(queueMutex_);
        filling_ = false;
        buffer->newData = true;
        buffer->sizeFilled = stored;
        buffer->frame = frame;
        switch (buffer->afterFill) {
            case Buffer::State::Input:
                moveToInput(buffer);
                break;
            case Buffer::State::Idle:
                buffer->state = Buffer::State::Idle;
                break;
            default:
                ++delivered_;
                moveToOutput(buffer);
        }
        fillDone_.notify_all();
    }
    if (failure) std::rethrow_exception(failure);
}

// --- Information -----------------------------------------------------------

DataStreamModule::Counters DataStreamModule::counters() const {
    std::lock_guard<std::mutex> lock(queueMutex_);
    Counters c;
    c.announced = announced_.size();
    c.delivered = delivered_;
    c.lost = lost_;
    c.input = input_.size() + (filling_ ? 1 : 0);
    c.output = output_.size();
    c.started = startedFrames_;
    c.grabbing = grabbing_;
    return c;
}

void DataStreamModule::getInfo(STREAM_INFO_CMD cmd, const InfoOut& out) {
    switch (cmd) {
        case STREAM_INFO_ID: return out.string(id_);
        case STREAM_INFO_NUM_DELIVERED: return out.uint64(counters().delivered);
        case STREAM_INFO_NUM_UNDERRUN: return out.uint64(counters().lost);
        case STREAM_INFO_NUM_ANNOUNCED: return out.size(static_cast<std::size_t>(counters().announced));
        case STREAM_INFO_NUM_QUEUED: return out.size(static_cast<std::size_t>(counters().input));
        case STREAM_INFO_NUM_AWAIT_DELIVERY: return out.size(static_cast<std::size_t>(counters().output));
        case STREAM_INFO_NUM_STARTED: return out.uint64(counters().started);
        case STREAM_INFO_PAYLOAD_SIZE: return out.size(payloadSize());
        case STREAM_INFO_IS_GRABBING: return out.boolean(counters().grabbing);
        // The remote device has a PayloadSize feature.
        case STREAM_INFO_DEFINES_PAYLOADSIZE: return out.boolean(false);
        case STREAM_INFO_TLTYPE: return out.string(TLTypeCustomName);
        case STREAM_INFO_NUM_CHUNKS_MAX: return out.size(0);
        case STREAM_INFO_BUF_ANNOUNCE_MIN: return out.size(kMinBuffers);
        case STREAM_INFO_BUF_ALIGNMENT: return out.size(1);
        case STREAM_INFO_FLOW_TABLE:
        case STREAM_INFO_GENDC_PREFETCH_DESCRIPTOR:
            throw GenTLError(GC_ERR_NO_DATA, "the stream uses neither flows nor GenDC");
        default: throwUnknownCommand();
    }
}

void DataStreamModule::getBufferInfo(void* bufferHandle, BUFFER_INFO_CMD cmd, const InfoOut& out) const {
    const auto buffer = findBuffer(bufferHandle);
    std::lock_guard<std::mutex> lock(queueMutex_);
    const Buffer& b = *buffer;
    switch (cmd) {  // information independent from the content
        case BUFFER_INFO_BASE: return out.pointer(b.data);
        case BUFFER_INFO_SIZE: return out.size(b.size);
        case BUFFER_INFO_USER_PTR: return out.pointer(b.userPointer);
        case BUFFER_INFO_NEW_DATA: return out.boolean(b.newData);
        case BUFFER_INFO_IS_QUEUED: return out.boolean(b.state != Buffer::State::Idle);
        case BUFFER_INFO_IS_ACQUIRING: return out.boolean(b.state == Buffer::State::Filling);
        case BUFFER_INFO_TLTYPE: return out.string(TLTypeCustomName);
        case BUFFER_INFO_SIZE_FILLED: return out.size(b.sizeFilled);
        case BUFFER_INFO_IS_COMPOSITE: return out.boolean(false);
        default: break;
    }
    if (cmd < BUFFER_INFO_BASE || cmd > BUFFER_INFO_IS_COMPOSITE) throwUnknownCommand();
    if (!b.newData) throw GenTLError(GC_ERR_NOT_AVAILABLE, "the buffer contains no image");
    const FrameInfo& f = b.frame;
    switch (cmd) {
        case BUFFER_INFO_TIMESTAMP: return out.uint64(f.timestampNs);
        case BUFFER_INFO_TIMESTAMP_NS: return out.uint64(f.timestampNs);
        case BUFFER_INFO_IS_INCOMPLETE: return out.boolean(b.sizeFilled < f.payloadSize);
        case BUFFER_INFO_WIDTH: return out.size(f.width);
        case BUFFER_INFO_HEIGHT: return out.size(f.height);
        case BUFFER_INFO_XOFFSET: return out.size(0);
        case BUFFER_INFO_YOFFSET: return out.size(0);
        case BUFFER_INFO_XPADDING: return out.size(0);
        case BUFFER_INFO_YPADDING: return out.size(0);
        case BUFFER_INFO_FRAMEID: return out.uint64(f.frameId);
        case BUFFER_INFO_IMAGEPRESENT: return out.boolean(true);
        case BUFFER_INFO_IMAGEOFFSET: return out.size(0);
        case BUFFER_INFO_PAYLOADTYPE: return out.size(PAYLOAD_TYPE_IMAGE);
        case BUFFER_INFO_PIXELFORMAT: return out.uint64(f.pixelFormat);
        case BUFFER_INFO_PIXELFORMAT_NAMESPACE: return out.uint64(PIXELFORMAT_NAMESPACE_PFNC_32BIT);
        case BUFFER_INFO_DELIVERED_IMAGEHEIGHT:
            return out.size(f.payloadSize == 0 ? 0 : b.sizeFilled / (f.payloadSize / f.height));
        case BUFFER_INFO_DELIVERED_CHUNKPAYLOADSIZE: return out.size(0);
        case BUFFER_INFO_CHUNKLAYOUTID: return out.uint64(0);
        case BUFFER_INFO_PIXEL_ENDIANNESS: return out.int32(PIXELENDIANNESS_LITTLE);
        case BUFFER_INFO_DATA_SIZE: return out.size(f.payloadSize);
        case BUFFER_INFO_DATA_LARGER_THAN_BUFFER: return out.boolean(f.payloadSize > b.size);
        case BUFFER_INFO_CONTAINS_CHUNKDATA: return out.boolean(false);
        default: throw GenTLError(GC_ERR_NOT_AVAILABLE, "not applicable to image buffers");
    }
}

// --- New Buffer event ------------------------------------------------------

std::shared_ptr<NewBufferEvent> DataStreamModule::registerEvent() {
    std::lock_guard<std::mutex> lock(queueMutex_);
    if (streamClosed_) throw GenTLError(GC_ERR_INVALID_HANDLE, "the stream is closed");
    if (event_) throw GenTLError(GC_ERR_RESOURCE_IN_USE, "the event is already registered");
    auto event = std::make_shared<NewBufferEvent>(weak_from_this());
    handles().add(event);
    event_ = event;
    return event;
}

void DataStreamModule::unregisterEvent() {
    std::lock_guard<std::mutex> lock(queueMutex_);
    if (!event_) throw GenTLError(GC_ERR_INVALID_PARAMETER, "the event is not registered");
    discardOutput();
    event_->registered_ = false;
    handles().remove(event_->handle());
    event_.reset();
    outputChanged_.notify_all();
}

void DataStreamModule::eventGetData(NewBufferEvent& event, void* buffer, std::size_t* size,
                                    std::uint64_t timeoutMs) {
    // About ten years: avoids overflows in the deadline computation.
    constexpr std::uint64_t kMaxTimeoutMs = 10ULL * 365 * 24 * 3600 * 1000;
    const bool infinite = timeoutMs == GENTL_INFINITE;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(infinite ? 0 : std::min(timeoutMs, kMaxTimeoutMs));

    if (buffer && *size < sizeof(EVENT_NEW_BUFFER_DATA))
        throw GenTLError(GC_ERR_BUFFER_TOO_SMALL, "event buffer too small");

    std::unique_lock<std::mutex> lock(queueMutex_);
    const auto ready = [&] {
        return !event.registered_ || event.pendingKills_ > 0 || !output_.empty() ||
               !failure_.empty();
    };
    if (infinite)
        outputChanged_.wait(lock, ready);
    else if (!outputChanged_.wait_until(lock, deadline, ready))
        throw GenTLError(GC_ERR_TIMEOUT, "no new buffer before the timeout");

    if (!event.registered_) throw GenTLError(GC_ERR_ABORT, "the event was unregistered");
    if (event.pendingKills_ > 0) {
        --event.pendingKills_;
        throw GenTLError(GC_ERR_ABORT, "the wait was terminated by EventKill");
    }
    if (output_.empty()) throw GenTLError(GC_ERR_IO, "the acquisition failed: " + failure_);
    const auto next = output_.front();
    output_.pop_front();
    next->state = Buffer::State::Idle;
    if (buffer) {
        EVENT_NEW_BUFFER_DATA data;
        data.BufferHandle = next->handle();
        data.pUserPointer = next->userPointer;
        std::memcpy(buffer, &data, sizeof(data));
    }
    *size = sizeof(EVENT_NEW_BUFFER_DATA);
}

void DataStreamModule::eventGetInfo(const NewBufferEvent& event, EVENT_INFO_CMD cmd,
                                    const InfoOut& out) const {
    std::lock_guard<std::mutex> lock(queueMutex_);
    switch (cmd) {
        case EVENT_EVENT_TYPE: return out.int32(EVENT_NEW_BUFFER);
        case EVENT_NUM_IN_QUEUE: return out.size(output_.size());
        case EVENT_NUM_FIRED: return out.uint64(event.fired_);
        case EVENT_SIZE_MAX: return out.size(sizeof(EVENT_NEW_BUFFER_DATA));
        case EVENT_INFO_DATA_SIZE_MAX: return out.size(sizeof(void*));
        default: throwUnknownCommand();
    }
}

void DataStreamModule::eventFlush(const NewBufferEvent& event) {
    std::lock_guard<std::mutex> lock(queueMutex_);
    if (event.registered_) discardOutput();
}

void DataStreamModule::eventKill(NewBufferEvent& event) {
    std::lock_guard<std::mutex> lock(queueMutex_);
    ++event.pendingKills_;
    outputChanged_.notify_one();
}

}  // namespace rgbd
