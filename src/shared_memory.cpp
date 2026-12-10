// Phase 3 IPC implementation: /dev/shm/trashtalk_v1 (PRD Phase 3 §4).
// Linux-only by design (tmpfs + flock); the Phase 1 console adapter remains
// available for non-Linux simulation. All mmap copies are native little-endian
// uint32 arrays, matching the contract's <I layout on the Pi/x86 targets.
#include "shared_memory.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <fstream>
#include <iostream>
#include <random>
#include <sstream>

namespace trashtalk {

namespace {

void Log(const std::string& line) { std::cout << line << std::endl; }

std::uint32_t MapLid(LidMode l) {
    // Contract lid_mode: 0 closed, 1 open.
    return l == LidMode::kClosed ? 0u : 1u;
}

const char* StateWireName(RobotState s) { return StateName(s); }

// Trim helper for CSV parsing.
std::string Trim(const std::string& s) {
    const auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return {};
    const auto e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

}  // namespace

// ---------------------------------------------------------------------------
// SharedBus
// ---------------------------------------------------------------------------
SharedBus::~SharedBus() {
    if (map_ != nullptr && map_ != MAP_FAILED) munmap(map_, kShmSize);
    if (fd_ >= 0) close(fd_);
}

SharedBus::SharedBus(SharedBus&& o) noexcept
    : fd_(o.fd_), map_(o.map_), path_(std::move(o.path_)), nonce_(o.nonce_) {
    o.fd_ = -1;
    o.map_ = nullptr;
}

SharedBus& SharedBus::operator=(SharedBus&& o) noexcept {
    if (this != &o) {
        if (map_ != nullptr && map_ != MAP_FAILED) munmap(map_, kShmSize);
        if (fd_ >= 0) close(fd_);
        fd_ = o.fd_;
        map_ = o.map_;
        path_ = std::move(o.path_);
        nonce_ = o.nonce_;
        o.fd_ = -1;
        o.map_ = nullptr;
    }
    return *this;
}

std::unique_ptr<SharedBus> SharedBus::Create(const std::string& path, std::string& err) {
    const int fd = ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0666);
    if (fd < 0) {
        err = "open(" + path + "): " + std::strerror(errno);
        return nullptr;
    }
    if (::ftruncate(fd, static_cast<off_t>(kShmSize)) != 0) {
        err = "ftruncate(" + path + "): " + std::strerror(errno);
        close(fd);
        return nullptr;
    }
    void* map = ::mmap(nullptr, kShmSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) {
        err = "mmap(" + path + "): " + std::strerror(errno);
        close(fd);
        return nullptr;
    }

    // Initialize (also resets a stale block from a previous session): zero
    // everything, then magic/version and a fresh session nonce. Attached
    // workers detect the nonce change and re-baseline instead of replaying.
    std::memset(map, 0, kShmSize);
    std::uint32_t nonce = 0;
    std::mt19937 rng(std::random_device{}());
    while (nonce == 0) nonce = rng();

    ShmSnapshot head;
    head.f[shm_off::kMagic / 4] = kShmMagic;
    head.f[shm_off::kVersion / 4] = kShmVersion;
    head.f[shm_off::kSessionNonce / 4] = nonce;
    std::memcpy(map, head.f, sizeof(head.f));

    auto bus = std::unique_ptr<SharedBus>(new SharedBus());
    bus->fd_ = fd;
    bus->map_ = map;
    bus->path_ = path;
    bus->nonce_ = nonce;
    return bus;
}

std::unique_ptr<SharedBus> SharedBus::Attach(const std::string& path, std::string& err) {
    const int fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        err = "open(" + path + "): " + std::strerror(errno);
        return nullptr;
    }
    struct stat st{};
    if (::fstat(fd, &st) != 0 || st.st_size != static_cast<off_t>(kShmSize)) {
        err = "unexpected size of " + path;
        close(fd);
        return nullptr;
    }
    void* map = ::mmap(nullptr, kShmSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) {
        err = "mmap(" + path + "): " + std::strerror(errno);
        close(fd);
        return nullptr;
    }
    ShmSnapshot head;
    std::memcpy(head.f, map, sizeof(head.f));
    if (head.f[shm_off::kMagic / 4] != kShmMagic ||
        head.f[shm_off::kVersion / 4] != kShmVersion) {
        err = "protocol mismatch (magic/version) on " + path;
        munmap(map, kShmSize);
        close(fd);
        return nullptr;
    }

    auto bus = std::unique_ptr<SharedBus>(new SharedBus());
    bus->fd_ = fd;
    bus->map_ = map;
    bus->path_ = path;
    bus->nonce_ = head.f[shm_off::kSessionNonce / 4];
    return bus;
}

ShmSnapshot SharedBus::Read() const {
    ShmSnapshot s;
    if (!valid()) return s;
    ::flock(fd_, LOCK_SH);
    std::memcpy(s.f, map_, sizeof(s.f));
    ::flock(fd_, LOCK_UN);
    return s;
}

void SharedBus::WriteCpp(std::uint32_t cpp_heartbeat, RobotState state,
                         std::uint32_t audio_request_id,
                         std::uint32_t audio_cancel_id, std::uint32_t clip_id,
                         LidMode lid) const {
    if (!valid()) return;
    std::uint32_t f[16];
    ::flock(fd_, LOCK_EX);
    std::memcpy(f, map_, sizeof(f));  // keep Python-owned fields intact
    f[shm_off::kCppHeartbeat / 4] = cpp_heartbeat;
    f[shm_off::kControllerConnected / 4] =
        state == RobotState::kTeleop ? 1u : 0u;  // TELEOP == manual mode
    f[shm_off::kRobotState / 4] = static_cast<std::uint32_t>(state);
    f[shm_off::kAudioRequestId / 4] = audio_request_id;
    f[shm_off::kAudioCancelId / 4] = audio_cancel_id;
    f[shm_off::kReservedFace / 4] = 0u;  // legacy face_mode stays reserved
    f[shm_off::kLidMode / 4] = MapLid(lid);
    f[shm_off::kClipId / 4] = clip_id;
    std::memcpy(map_, f, sizeof(f));
    ::flock(fd_, LOCK_UN);
}

// ---------------------------------------------------------------------------
// Clip manifest
// ---------------------------------------------------------------------------
namespace {

// CSV row -> fields; commas inside "double quotes" stay in the field ("" = one quote).
// convert_audio.py writes names like "Ew, Brother, Ew!.wav" this way.
std::vector<std::string> SplitCsvLine(const std::string& line) {
    std::vector<std::string> out(1);
    bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        const char ch = line[i];
        if (quoted) {
            if (ch == '"' && i + 1 < line.size() && line[i + 1] == '"') {
                out.back().push_back('"');
                ++i;
            } else if (ch == '"') {
                quoted = false;
            } else {
                out.back().push_back(ch);
            }
        } else if (ch == '"') {
            quoted = true;
        } else if (ch == ',') {
            out.emplace_back();
        } else {
            out.back().push_back(ch);
        }
    }
    return out;
}

}  // namespace

ClipManifest LoadClipManifest(const std::string& path, std::string& err) {
    std::ifstream in(path);
    if (!in) {
        err = "cannot open " + path;
        return {};
    }
    ClipManifest m;
    std::string line;
    std::size_t lineno = 0;
    while (std::getline(in, line)) {
        ++lineno;
        line = Trim(line);
        if (line.empty() || line[0] == '#') continue;  // '#' inside a file name is fine
        const std::vector<std::string> cols = SplitCsvLine(line);
        if (cols.size() != 3) {
            err = path + ":" + std::to_string(lineno) + ": malformed row (need 3 columns)";
            return {};
        }
        const std::string id_s = Trim(cols[0]);
        const std::string file_s = Trim(cols[1]);
        const std::string dur_s = Trim(cols[2]);
        if (id_s == "id" && file_s == "file") continue;  // "id,file,duration_ms" header
        std::uint32_t id = 0;
        int dur = 0;
        try {
            id = static_cast<std::uint32_t>(std::stoul(id_s));
            dur = std::stoi(dur_s);
        } catch (const std::exception&) {
            err = path + ":" + std::to_string(lineno) + ": non-numeric id/duration";
            return {};
        }
        const std::string file = file_s;
        if (id == 0 || dur <= 0 || file.empty()) {
            err = path + ":" + std::to_string(lineno) + ": invalid values";
            return {};
        }
        if (m.count(id)) {
            err = path + ":" + std::to_string(lineno) + ": duplicate id " +
                  std::to_string(id);
            return {};
        }
        m[id] = ClipInfo{file, dur};
    }
    if (m.empty() && err.empty()) err = "no clip rows in " + path;
    return m;
}

// ---------------------------------------------------------------------------
// ShmBridge
// ---------------------------------------------------------------------------
ShmBridge::ShmBridge(RobotController& robot, HardwareIface& hw, SharedBus& bus,
                     ShuffleBag& bag, ClipManifest clips, BridgeConfig cfg)
    : robot_(robot),
      hw_(hw),
      bus_(bus),
      bag_(bag),
      clips_(std::move(clips)),
      cfg_(cfg),
      manual_mouth_(cfg.mouth),
      last_hb_change_(std::chrono::steady_clock::now()) {}

void ShmBridge::AttachMockStartHook() {
    robot_.SetMockStartHook([this] { return OnMockStart(); });
}

std::chrono::milliseconds ShmBridge::OnMockStart() {
    pending_clip_.reset();
    const auto clip = bag_.Draw();
    if (!clip) {
        Log("[IPC] shuffle bag empty (empty manifest?) -> default timeout");
        return cfg_.default_speech_timeout;
    }
    pending_clip_ = clip;
    auto it = clips_.find(*clip);
    const int ms = it != clips_.end() ? it->second.duration_ms : 0;
    Log("[IPC] drew clip " + std::to_string(*clip) + " (" +
        (it != clips_.end() ? it->second.file : "?") + ", " + std::to_string(ms) +
        " ms) bag remaining=" + std::to_string(bag_.remaining()));
    return std::chrono::milliseconds(ms) + std::chrono::seconds(3);  // P3-R11
}

void ShmBridge::Tick() {
    if (!bus_.valid()) return;
    const ShmSnapshot snap = bus_.Read();
    const auto now = std::chrono::steady_clock::now();

    // ---- vision -> FSM: debounced level, heartbeat staleness guard (P3-R08)
    const std::uint32_t hb = snap.at(shm_off::kVisionHeartbeat);
    if (hb != last_hb_) {
        last_hb_ = hb;
        last_hb_change_ = now;
        stale_logged_ = false;
    }
    const bool stale = hb == 0 || now - last_hb_change_ > cfg_.vision_stale;
    if (stale && !stale_logged_) {
        Log("[IPC] VISION_STALE: no vision heartbeat for " +
            std::to_string(cfg_.vision_stale.count()) + " ms; detection unavailable");
        stale_logged_ = true;
    }
    const int level =
        (!stale && snap.at(shm_off::kObjectPresent) == 1) ? 1 : 0;
    if (level != vision_level_) {
        vision_level_ = level;
        Log(std::string("[IPC] vision level -> ") + std::to_string(level) +
            (stale ? " (stale)" : ""));
        Event e;
        e.type = level ? EventType::kObjectPresent : EventType::kObjectAbsent;
        robot_.Post(e);
    }

    // ---- audio -> FSM: forward the completion event once; the FSM itself
    // re-validates the request id, so stale completions stay harmless.
    const std::uint32_t completed = snap.at(shm_off::kAudioCompletedId);
    const std::uint32_t status = snap.at(shm_off::kAudioStatus);
    if (completed != 0 && completed != last_completed_seen_) {
        last_completed_seen_ = completed;
        if (completed == cancel_field_ &&
            status == static_cast<std::uint32_t>(ShmAudioStatus::kCanceled)) {
            cancel_field_ = 0;  // worker acknowledged the cancel
        }
        if (manual_in_flight_ && completed == manual_in_flight_->request_id) {
            Log("[IPC] manual say request=" + std::to_string(completed) +
                " finished status=" + StatusName(status));
            manual_in_flight_.reset();
            robot_.SetManualSpeechActive(false);
        } else if (fsm_in_flight_ && completed == fsm_in_flight_->request_id &&
                   (status == static_cast<std::uint32_t>(ShmAudioStatus::kDone) ||
                    status == static_cast<std::uint32_t>(ShmAudioStatus::kError))) {
            Log("[IPC] audio request=" + std::to_string(completed) +
                " completed status=" + StatusName(status));
            Event e;
            e.type = status == static_cast<std::uint32_t>(ShmAudioStatus::kDone)
                         ? EventType::kTtsDone
                         : EventType::kTtsError;
            e.request_id = completed;
            robot_.Post(e);
        }
    }

    if (manual_in_flight_ && now > manual_deadline_) {
        Log("[IPC] manual say request=" +
            std::to_string(manual_in_flight_->request_id) +
            " timed out (audio worker down?)");
        manual_in_flight_.reset();
        robot_.SetManualSpeechActive(false);
    }

    // ---- audio -> FSM: forward PLAYING once per request so the lid animates
    // only while the worker confirms playback; the FSM re-validates the id.
    const bool playing =
        status == static_cast<std::uint32_t>(ShmAudioStatus::kPlaying);
    if (fsm_in_flight_ && playing &&
        playing_announced_ != fsm_in_flight_->request_id) {
        playing_announced_ = fsm_in_flight_->request_id;
        Event e;
        e.type = EventType::kAudioPlaying;
        e.request_id = fsm_in_flight_->request_id;
        robot_.Post(e);
    }
    if (manual_in_flight_ && playing) {
        if (!manual_speaking_) {
            manual_speaking_ = true;
            manual_lid_next_ = now;  // first toggle immediately
            manual_mouth_.Start(now);
        }
        if (cfg_.mouth.enabled) {
            const int pct = manual_mouth_.Next(now);
            if (pct >= 0) hw_.SetLidPercent(pct);
        } else if (now >= manual_lid_next_) {
            hw_.SetLid(hw_.last_lid() == LidMode::kOpen ? LidMode::kClosed
                                                        : LidMode::kOpen);
            manual_lid_next_ = now + cfg_.lid_toggle;
        }
    } else if (manual_speaking_) {
        manual_speaking_ = false;
        hw_.SetLid(LidMode::kClosed);
    }

    // ---- FSM update (may enter/leave MOCKING; hook draws the clip) ----
    robot_.Update();

    // ---- FSM -> shm ----
    const RobotState st = robot_.state();
    const std::uint32_t active = robot_.active_request_id();
    if (manual_in_flight_ && st != RobotState::kTeleop) {
        cancel_field_ = manual_in_flight_->request_id;
        if (manual_in_flight_->from_bag) {
            bag_.Return(manual_in_flight_->clip_id);
        }
        Log("[IPC] manual say request=" +
            std::to_string(manual_in_flight_->request_id) +
            " canceled (left TELEOP)");
        manual_in_flight_.reset();
        robot_.SetManualSpeechActive(false);
        if (manual_speaking_) {
            manual_speaking_ = false;
            hw_.SetLid(LidMode::kClosed);
        }
    }
    if (st == RobotState::kMocking && active != 0) {
        if (active != written_request_) {
            written_request_ = active;
            cancel_field_ = 0;
            playing_announced_ = 0;
            if (pending_clip_) {
                fsm_in_flight_ = InFlight{active, *pending_clip_, true};
                written_clip_ = *pending_clip_;
                auto it = clips_.find(*pending_clip_);
                Log("[IPC] audio request=" + std::to_string(active) + " clip=" +
                    std::to_string(*pending_clip_) + " (" +
                    (it != clips_.end() ? it->second.file : "?") + ")");
            } else {
                Log("[IPC] audio request=" + std::to_string(active) +
                    " has no clip (empty manifest)");
            }
            pending_clip_.reset();
        }
    } else if (fsm_in_flight_) {
        if (st == RobotState::kTeleop) {
            // Takeover: cancel the worker and return the clip to the bag
            // (a clip nobody heard must not be burned).
            cancel_field_ = fsm_in_flight_->request_id;
            bag_.Return(fsm_in_flight_->clip_id);
            Log("[IPC] audio cancel request=" +
                std::to_string(fsm_in_flight_->request_id) +
                " (takeover), clip returned to bag");
        } else {
            // done/error/timeout consume the clip: it is simply not returned.
            Log("[IPC] clip " + std::to_string(fsm_in_flight_->clip_id) +
                " consumed (" + StateWireName(st) + ")");
        }
        fsm_in_flight_.reset();
        playing_announced_ = 0;
    }

    bus_.WriteCpp(++heartbeat_, st, written_request_, cancel_field_,
                  written_clip_, hw_.last_lid());
}

bool ShmBridge::StartManualClip(std::uint32_t clip_id, bool from_bag,
                                std::string& err) {
    if (!bus_.valid()) {
        err = "shared memory not running";
        return false;
    }
    if (robot_.state() != RobotState::kTeleop) {
        err = "say requires TELEOP (manual mode)";
        return false;
    }
    if (manual_in_flight_) {
        err = "BUSY";
        return false;
    }
    const auto it = clips_.find(clip_id);
    if (it == clips_.end()) {
        err = "unknown clip_id " + std::to_string(clip_id);
        return false;
    }
    // Demo default (Phase 4 §8): block manual motion while speech is active
    // unless allow_motion_during_manual_speech is enabled in config.
    robot_.SetManualSpeechActive(true);

    const std::uint32_t id = robot_.NextRequestId();
    written_request_ = id;  // sticky: published by the next Tick()
    written_clip_ = clip_id;
    cancel_field_ = 0;
    manual_in_flight_ = InFlight{id, clip_id, from_bag};
    manual_deadline_ =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(it->second.duration_ms) + std::chrono::seconds(3);
    Log("[IPC] manual say request=" + std::to_string(id) + " clip=" +
        std::to_string(clip_id) + " (" + it->second.file + ")" +
        (from_bag ? " [bag]" : ""));
    return true;
}

bool ShmBridge::Say(std::uint32_t clip_id, std::string& err) {
    return StartManualClip(clip_id, false, err);
}

bool ShmBridge::SayRecorded(std::string& err) {
    if (!bus_.valid()) {
        err = "shared memory not running";
        return false;
    }
    if (robot_.state() != RobotState::kTeleop) {
        err = "say requires TELEOP (manual mode)";
        return false;
    }
    if (manual_in_flight_) {
        err = "BUSY";
        return false;
    }
    const auto clip = bag_.Draw();
    if (!clip) {
        err = "shuffle bag is empty";
        return false;
    }
    if (!StartManualClip(*clip, true, err)) {
        bag_.Return(*clip);
        return false;
    }
    return true;
}

const char* ShmBridge::StatusName(std::uint32_t status) {
    switch (status) {
        case 0: return "idle";
        case 1: return "playing";
        case 2: return "done";
        case 3: return "error";
        case 4: return "canceled";
        default: return "?";
    }
}

}  // namespace trashtalk
