// femto_record: record depth, IR and colour from the robot's Orbbec cameras through Orbbec SDK v1
// (or v2), with each device's factory calibration: the two Femto Bolts, and with --labels naming it,
// the DaBai DCW (docs/adr/0040 amendment 1). Built and run on the Jetson by `just femto-record`
// (robot/femto/femto-record.sh). Moves nothing.
//
// Layout of <out>/<label>/:
//   calibration.json          serial, firmware, USB port, device kind, sync config, the depth mode (Femto Bolt:
//                             name, nominal field of view, range, exposure and illuminator), the illumination and
//                             exposure properties the device reports, intrinsics/distortion of the recorded
//                             depth/IR/colour profiles, their extrinsics (mm), every factory camera-param group
//   depth/NNNNNN.png          16-bit depth (PNG, lossless): millimetres times summary.json's depth_value_scale_mm
//                             (1.0 on the Femto Bolt; the DaBai's is recorded, never assumed)
//   ir/NNNNNN.png             16-bit IR (every --ir-every'th frame only; the DaBai's with --dabai-ir-every)
//   color/NNNNNN.jpg          the camera's own MJPEG bytes, not re-encoded (.raw when the device sends another
//                             format: the bytes as delivered, the format in calibration.json)
//   aligned/NNNNNN_depth.png  depth aligned to colour, a few samples
//   index_<stream>.csv        one row per frame the SDK delivered: our sequence, SDK frame index,
//                             device timestamp (us), SDK system timestamp (us), global timestamp
//                             (us), host CLOCK_MONOTONIC and CLOCK_REALTIME at callback (ns),
//                             bytes, file ("" if not written, with the reason in `note`)
// <out>/summary.json: the depth mode, frame counts, SDK frame-index gaps and writer-queue drops per stream,
// each camera's chosen profiles and depth value scale.
// Nothing is dropped silently: every delivered frame has an index row, every gap is counted, a camera
// named in --labels that is not connected stops the recording before anything starts, and a recording
// stopped by the disk floor (--min-free-gb) says so in summary.json and exits 7.
//
// Settings for reconstruction (docs/adr/0040 amendment 2). Every one is opt-in: without these options the
// recorder leaves each device as it found it, as before.
//   --soft-filter keep|on|off, --soft-filter-max-diff N, --soft-filter-speckle N
//                             the SDK's soft (speckle) filter on the Femto Bolt's depth, on by default in the SDK
//                             (maxDiff 300, maxSpeckleSize 25). Host-side, so what it removes cannot be recovered later
//   --prop NAME=VALUE         any other property, by a name in kProps or by numeric id (repeatable)
//   --warmup-s S              stream S seconds before recording; those frames are counted, not written
//   --temp-every-s S          the device temperature (laser, sensor, board) to temperature.csv every S s (default 5)
//   --sync MODE, --sync-roles label=MODE,..., --depth-delay-us label=N,..., --color-delay-us label=N,...,
//   --trigger-out keep|on|off hardware sync through the sync hub: MODE keep | standalone | free-run | primary |
//                             secondary. Secondaries start first; one that delivers nothing within
//                             --secondary-timeout-s (no trigger: cable or primary) stops the run (exit 8). Overlapping
//                             depth cameras need captures >= 160 us apart (--depth-delay-us right=160)
//   --post-filters SPEC       the SDK's host-side depth filters, in order, written to depth_filtered/ beside the raw
//                             depth (never instead of it): spatial|spatial-fast|spatial-moderate|temporal|holefill|
//                             threshold|noise|edge|decimation, parameters as name:key=value:key=value (parseFilters)
//   --sync-reset              set every labelled Femto Bolt back to standalone (the state read on 2026-12-01), then exit
// Whatever the recorder changes on a device it sets back when it ends, on every exit path it controls; femto-record.sh
// runs --sync-reset after a run that changed the sync mode, should the recorder have died.
// More outputs per camera with these options: temperature.csv; depth_filtered/NNNNNN.png and index_depth_filtered.csv;
// calibration.json "settings" (every value before and after); summary.json "warmup_s", "settings_restored", temperatures.

#ifndef FEMTOD_NO_SDK
#include <libobsensor/ObSensor.hpp>
#endif
#include <png.h>

// One source for both Orbbec SDK generations. SDK v2 needs Femto Bolt firmware >= 1.1.2; with
// older firmware (ours shipped 1.0.9) v2 fails with "Failed to get NVRAM data, timeout!", so the
// recorder is built against SDK v1 (1.10.x, Femto Bolt firmware >= 1.0.6) with -DOB_SDK_V1. SDK v1
// is also the one that still opens the DaBai DCW (an OpenNI-protocol device; v2 dropped those).
// -DFEMTOD_NO_SDK builds the resident service's replay source alone, with no Orbbec SDK (docs/femtod-protocol.md 7).
#ifndef FEMTOD_NO_SDK
#ifdef OB_SDK_V1
#define F_INDEX(f) (f)->index()
#define F_DATA(f) (static_cast<const uint8_t *>((f)->data()))
#define F_SIZE(f) (f)->dataSize()
#define F_FMT(f) (f)->format()
#define F_TS(f) (f)->timeStampUs()
#define F_SYS(f) (f)->systemTimeStampUs()
#define F_GLB(f) (f)->globalTimeStampUs()
#define V_W(v) (v)->width()
#define V_H(v) (v)->height()
#define P_TYPE(p) (p)->type()
#define P_FMT(p) (p)->format()
#define P_W(p) (p)->width()
#define P_H(p) (p)->height()
#define P_FPS(p) (p)->fps()
#define L_COUNT(l) (l)->count()
#define DL_COUNT(l) (l)->deviceCount()
#define DL_SERIAL(l, i) (l)->serialNumber(i)
#define I_NAME(i) (i)->name()
#define I_SERIAL(i) (i)->serialNumber()
#define I_UID(i) (i)->uid()
#define I_FW(i) (i)->firmwareVersion()
#define I_CONN(i) (i)->connectionType()
#define I_PID(i) (i)->pid()
#define S_TYPE(s) (s)->type()
#define SDK_GEN "v1"
#define E_MSG(e) (e).getMessage()
#define D_MODEL(d) -1
#else
#define F_INDEX(f) (f)->getIndex()
#define F_DATA(f) (static_cast<const uint8_t *>((f)->getData()))
#define F_SIZE(f) (f)->getDataSize()
#define F_FMT(f) (f)->getFormat()
#define F_TS(f) (f)->getTimeStampUs()
#define F_SYS(f) (f)->getSystemTimeStampUs()
#define F_GLB(f) (f)->getGlobalTimeStampUs()
#define V_W(v) (v)->getWidth()
#define V_H(v) (v)->getHeight()
#define P_TYPE(p) (p)->getType()
#define P_FMT(p) (p)->getFormat()
#define P_W(p) (p)->getWidth()
#define P_H(p) (p)->getHeight()
#define P_FPS(p) (p)->getFps()
#define L_COUNT(l) (l)->getCount()
#define DL_COUNT(l) (l)->getCount()
#define DL_SERIAL(l, i) (l)->getSerialNumber(i)
#define I_NAME(i) (i)->getName()
#define I_SERIAL(i) (i)->getSerialNumber()
#define I_UID(i) (i)->getUid()
#define I_FW(i) (i)->getFirmwareVersion()
#define I_CONN(i) (i)->getConnectionType()
#define I_PID(i) (i)->getPid()
#define S_TYPE(s) (s)->getType()
#define SDK_GEN "v2"
#define E_MSG(e) (e).what()
#define D_MODEL(d) int((d).model)
#endif
#endif  // FEMTOD_NO_SDK

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <climits>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <dirent.h>
#include <fcntl.h>
#include <ftw.h>
#include <functional>
#include <grp.h>
#include <poll.h>
#include <pwd.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <sys/un.h>
#include <unistd.h>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <new>
#include <cstdlib>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/vfs.h>
#include <thread>
#include <vector>

namespace {

int64_t clockNs(clockid_t id) {
    timespec ts{};
    clock_gettime(id, &ts);
    return int64_t(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

// The user every file and folder of a job goes to (the service runs as root; the recon scripts read as jetson): each
// file is given before it is renamed into place, so one read while the job runs (femtoctl still --tar) has the same
// owner as one read after it.
uid_t g_ownUid = uid_t(-1);
gid_t g_ownGid = gid_t(-1);
void ownPath(const std::string &p) {
    if(geteuid() == 0 && g_ownUid != uid_t(-1) && lchown(p.c_str(), g_ownUid, g_ownGid) != 0) {}
}

// Makes p and every missing folder above it. Each folder it makes goes to the job's user (ownPath), so a `dir=` whose
// parent did not exist yet (/dev/shm/femtod after a reboot) is jetson's, and jetson's femtoctl can delete what it streamed
// from there; folders that were already there keep their owner.
void mkdirs(const std::string &p) {
    std::string acc;
    std::stringstream ss(p);
    std::string part;
    if(!p.empty() && p[0] == '/') acc = "/";
    while(std::getline(ss, part, '/')) {
        if(part.empty()) continue;
        acc += part + "/";
        if(mkdir(acc.c_str(), 0755) == 0) ownPath(acc);
    }
}

bool writePng16(const std::string &path, const uint8_t *data, int w, int h, int level = 1) {
    FILE *fp = fopen(path.c_str(), "wb");
    if(!fp) return false;
    png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    png_infop   info = png ? png_create_info_struct(png) : nullptr;
    if(!png || !info || setjmp(png_jmpbuf(png))) {
        if(png) png_destroy_write_struct(&png, info ? &info : nullptr);
        fclose(fp);
        return false;
    }
    png_init_io(png, fp);
    png_set_compression_level(png, level);
    png_set_filter(png, 0, PNG_FILTER_SUB);
    png_set_IHDR(png, info, w, h, 16, PNG_COLOR_TYPE_GRAY, PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
    png_write_info(png, info);
    png_set_swap(png);  // our buffer is little-endian; PNG is big-endian
    for(int y = 0; y < h; ++y) png_write_row(png, const_cast<png_bytep>(data + size_t(y) * w * 2));
    png_write_end(png, nullptr);
    png_destroy_write_struct(&png, &info);
    return fclose(fp) == 0;
}

bool writeRaw(const std::string &path, const uint8_t *data, size_t n) {
    FILE *fp = fopen(path.c_str(), "wb");
    if(!fp) return false;
    bool ok = fwrite(data, 1, n, fp) == n;
    return (fclose(fp) == 0) && ok;
}

// The name a file is written under before it is renamed to its own: in the same folder, so the rename is atomic, and
// starting with '.', so no reader's glob or listing of finished files takes it (docs/femtod-protocol.md section 4).
std::string tmpName(const std::string &path) {
    size_t s = path.rfind('/');
    s        = s == std::string::npos ? 0 : s + 1;
    return path.substr(0, s) + "." + path.substr(s) + ".tmp";
}

// Puts a file in place whole: written under tmpName, then renamed. A failure leaves nothing behind.
bool renameInto(const std::string &tmp, const std::string &path, bool ok) {
    if(ok) ownPath(tmp);
    if(ok && rename(tmp.c_str(), path.c_str()) == 0) return true;
    unlink(tmp.c_str());
    return false;
}

bool writeFileAtomic(const std::string &path, const std::string &text) {
    std::string tmp = tmpName(path);
    return renameInto(tmp, path, writeRaw(tmp, reinterpret_cast<const uint8_t *>(text.data()), text.size()));
}

struct Job {
    std::string          path;
    std::vector<uint8_t> data;
    int                  w = 0, h = 0;
    bool                 png16 = false;
    // The resident service (--serve) writes straight from its frame ring, never copying: src/srcN instead of data,
    // its PNG level, and done() once the file is written (it hands the ring slot back). Unused by a recording.
    const uint8_t        *src = nullptr;
    size_t                srcN = 0;
    int                   level = 1;
    std::function<void(bool)> done;
};

// Bounded writer pool: a full queue drops the frame and counts it (reported per stream).
class Writer {
public:
    Writer(size_t cap, int threads) : cap_(cap) {
        for(int i = 0; i < threads; ++i) th_.emplace_back([this] { run(); });
    }
    ~Writer() { finish(); }
    bool push(Job &&j) {
        std::lock_guard<std::mutex> lk(m_);
        if(q_.size() >= cap_) return false;
        q_.push_back(std::move(j));
        maxDepth_ = std::max(maxDepth_, q_.size());
        cv_.notify_one();
        return true;
    }
    void finish() {
        {
            std::lock_guard<std::mutex> lk(m_);
            if(done_) return;
            done_ = true;
        }
        cv_.notify_all();
        for(auto &t: th_) t.join();
    }
    size_t failures() const { return failures_; }
    size_t maxDepth() const { return maxDepth_; }

private:
    void run() {
        for(;;) {
            Job j;
            {
                std::unique_lock<std::mutex> lk(m_);
                cv_.wait(lk, [this] { return done_ || !q_.empty(); });
                if(q_.empty()) return;
                j = std::move(q_.front());
                q_.pop_front();
            }
            const uint8_t *p = j.src ? j.src : j.data.data();
            size_t         n = j.src ? j.srcN : j.data.size();
            std::string tmp = tmpName(j.path);  // a reader sees the file whole or not at all
            bool ok = renameInto(tmp, j.path, j.png16 ? writePng16(tmp, p, j.w, j.h, j.level) : writeRaw(tmp, p, n));
            if(!ok) {
                failures_++;
                std::cerr << "write failed: " << j.path << std::endl;
            }
            if(j.done) j.done(ok);
        }
    }
    size_t                   cap_;
    std::mutex               m_;
    std::condition_variable  cv_;
    std::deque<Job>          q_;
    std::vector<std::thread> th_;
    bool                     done_ = false;
    std::atomic<size_t>      failures_{0};
    size_t                   maxDepth_ = 0;
};

struct StreamStats {
    uint64_t delivered = 0, written = 0, skipped = 0, queueDrops = 0, indexGaps = 0, missedFrames = 0;
    int64_t  lastIndex = -1;
    uint64_t firstDevUs = 0, lastDevUs = 0;
    int64_t  firstMonoNs = 0, lastMonoNs = 0;
};

// The Femto Bolt's depth modes (Orbbec's Femto Bolt hardware specifications, the Azure Kinect DK's modes): the
// resolution selects the mode, and with it the illuminator. Our SDK v1 offers exactly these frame rates for them
// (the profile list in the 2026-12-01 recordings' SDK logs).
struct DepthMode {
    const char *name;
    int         w, h;
    int         fps[4];
    int         fpsCount;
    double      hfovDeg, vfovDeg, rangeMinM, rangeMaxM, exposureMs;
    const char *illumination;
};

const DepthMode kDepthModes[] = {
    {"nfov_unbinned", 640, 576, {5, 15, 25, 30}, 4, 75, 65, 0.5, 3.86, 12.8, "narrow-FoV (NFOV) 850 nm illuminator"},
    {"nfov_binned", 320, 288, {5, 15, 25, 30}, 4, 75, 65, 0.5, 5.46, 12.8, "narrow-FoV (NFOV) 850 nm illuminator; 2x2 binned in software"},
    {"wfov_binned", 512, 512, {5, 15, 25, 30}, 4, 120, 120, 0.25, 2.88, 12.8, "wide-FoV (WFOV) 850 nm illuminator; 2x2 binned"},
    {"wfov_unbinned", 1024, 1024, {5, 15}, 2, 120, 120, 0.25, 2.21, 20.3, "wide-FoV (WFOV) 850 nm illuminator"},
};

const DepthMode *findDepthMode(const std::string &name) {
    for(auto &m: kDepthModes)
        if(name == m.name) return &m;
    return nullptr;
}

bool modeAllowsFps(const DepthMode &m, int fps) {
    for(int i = 0; i < m.fpsCount; ++i)
        if(m.fps[i] == fps) return true;
    return false;
}

std::string modeFpsList(const DepthMode &m) {
    std::ostringstream o;
    for(int i = 0; i < m.fpsCount; ++i) o << (i ? "," : "") << m.fps[i];
    return o.str();
}

struct Args {
    std::string out;
    double      seconds = 120;
    int         fps = 5;
    std::string depthMode = "nfov_unbinned";  // the Femto Bolts' depth mode
    bool        depthModeGiven = false, depthGiven = false;
    int         depthW = 640, depthH = 576;  // --depth WxH (legacy; sets the resolution, so the mode, directly)
    int         colorW = 1280, colorH = 720;
    int         irEvery = 5;
    int         alignedSamples = 3;
    std::string syncMode = "keep";  // keep | standalone | free-run
    std::string portMap;            // "serial=label,serial=label"
    bool        probeOnly = false;
    std::string only;    // record only the device whose label or serial matches
    std::string logDir;  // SDK debug log directory (empty: warnings to the console only)
    bool        ignorePower = false;
    double      minFreeGb = 3.5;  // stop recording below this much free space on the output's file system
    // Any other Orbbec camera named in --labels (the DaBai DCW): its own profiles, chosen from what it offers.
    int         otherFps = 0;             // 0: --fps
    std::string otherDepth = "auto";      // WxH | auto (the largest 16-bit depth profile at the rate)
    std::string otherColor = "auto";      // WxH | auto (1280x720 MJPEG, else the largest MJPEG, else the largest) | none
    int         otherIrEvery = 0;         // 0: no IR (a structured-light camera may not stream IR beside depth)
    // Settings for reconstruction (docs/adr/0040 amendment 2): opt-in, the defaults change nothing.
    std::string softFilter = "keep";      // keep | on | off: OB_PROP_DEPTH_SOFT_FILTER_BOOL
    int         softMaxDiff = -1;         // -1 keep: OB_PROP_DEPTH_MAX_DIFF_INT
    int         softSpeckle = -1;         // -1 keep: OB_PROP_DEPTH_MAX_SPECKLE_SIZE_INT
    std::vector<std::string> props;       // --prop NAME=VALUE, in order
    double      warmupS = 0;              // stream this long before recording
    double      tempEveryS = 5;           // device temperature log period; 0 off
    std::string syncRoles;                // "left=primary,right=secondary": per label, over --sync
    std::string depthDelays, colorDelays; // "right=160" (us), per label; a bare number applies to every camera
    std::string triggerOut = "keep";      // keep | on | off
    double      secondaryTimeoutS = 5;    // a secondary with no frame by then has no trigger
    std::string postFilters;              // the SDK's host filters for depth_filtered/
    bool        syncReset = false;        // set every labelled Femto Bolt to standalone and exit
    int         colorFps = 0;             // the Femto Bolts' colour rate; 0: --fps (femto-record never sets it; --serve does)
};

// A JSON string's body: '"', '\\' and every control character escaped, so a reason or path with a newline in it stays on
// its one protocol line (the clients read one JSON object per line). Bytes >= 0x80 pass as they are (UTF-8).
std::string jsonEsc(const std::string &s) {
    std::string o;
    o.reserve(s.size());
    for(char ch: s) {
        unsigned char c = static_cast<unsigned char>(ch);
        if(c == '"' || c == '\\') { o += '\\'; o += ch; }
        else if(c == '\n') o += "\\n";
        else if(c == '\r') o += "\\r";
        else if(c == '\t') o += "\\t";
        else if(c < 0x20 || c == 0x7f) {
            char b[8];
            snprintf(b, sizeof b, "\\u%04x", unsigned(c));
            o += b;
        } else o += ch;
    }
    return o;
}

double freeGb(const std::string &path) {
    struct statvfs v {};
    if(statvfs(path.c_str(), &v) != 0) return -1;
    return double(v.f_bavail) * double(v.f_frsize) / 1e9;
}

// True when path is on a RAM-backed file system (tmpfs: /dev/shm, /run, /tmp on some systems). A still streamed out of
// /dev/shm is held there only while it is sent, and the Nano's /dev/shm is about 2 GB of its 4 GB RAM, so min_free_gb
// (sized for the eMMC, 3.5 GB) would refuse every one: such a folder gets min_free_tmpfs_mb plus the job's estimate
// instead (docs/femtod-protocol.md section 6).
bool onTmpfs(const std::string &path) {
    struct statfs f {};
    return statfs(path.c_str(), &f) == 0 && static_cast<unsigned long>(f.f_type) == 0x01021994UL;  // TMPFS_MAGIC
}

bool parseSize(const std::string &s, int &w, int &h) { return sscanf(s.c_str(), "%dx%d", &w, &h) == 2 && w > 0 && h > 0; }

#ifndef FEMTOD_NO_SDK
std::string intrJson(const OBCameraIntrinsic &i) {
    std::ostringstream o;
    o.precision(9);
    o << "{\"fx\":" << i.fx << ",\"fy\":" << i.fy << ",\"cx\":" << i.cx << ",\"cy\":" << i.cy << ",\"width\":" << i.width << ",\"height\":" << i.height << "}";
    return o.str();
}

std::string distJson(const OBCameraDistortion &d) {
    std::ostringstream o;
    o.precision(9);
    o << "{\"k1\":" << d.k1 << ",\"k2\":" << d.k2 << ",\"k3\":" << d.k3 << ",\"k4\":" << d.k4 << ",\"k5\":" << d.k5 << ",\"k6\":" << d.k6 << ",\"p1\":" << d.p1
      << ",\"p2\":" << d.p2 << ",\"model\":" << D_MODEL(d) << "}";
    return o.str();
}

std::string extrJson(const OBExtrinsic &e) {
    std::ostringstream o;
    o.precision(9);
    o << "{\"rot\":[";
    for(int i = 0; i < 9; ++i) o << (i ? "," : "") << e.rot[i];
    o << "],\"trans_mm\":[";
    for(int i = 0; i < 3; ++i) o << (i ? "," : "") << e.trans[i];
    o << "]}";
    return o.str();
}

std::string syncJson(const OBMultiDeviceSyncConfig &c) {
    std::ostringstream o;
    o << "{\"syncMode\":" << int(c.syncMode) << ",\"depthDelayUs\":" << c.depthDelayUs << ",\"colorDelayUs\":" << c.colorDelayUs
      << ",\"trigger2ImageDelayUs\":" << c.trigger2ImageDelayUs << ",\"triggerOutEnable\":" << (c.triggerOutEnable ? "true" : "false")
      << ",\"triggerOutDelayUs\":" << c.triggerOutDelayUs << ",\"framesPerTrigger\":" << c.framesPerTrigger << "}";
    return o.str();
}

std::string fmtName(OBFormat f) {
    switch(f) {
    case OB_FORMAT_YUYV: return "YUYV";
    case OB_FORMAT_MJPG: return "MJPG";
    case OB_FORMAT_Y16: return "Y16";
    case OB_FORMAT_Y8: return "Y8";
    case OB_FORMAT_RGB: return "RGB";
    case OB_FORMAT_Z16: return "Z16";
    case OB_FORMAT_Y10: return "Y10";
    case OB_FORMAT_Y11: return "Y11";
    case OB_FORMAT_Y12: return "Y12";
    default: return "format" + std::to_string(int(f));
    }
}

std::string profStr(const std::shared_ptr<ob::VideoStreamProfile> &p) {
    std::ostringstream o;
    o << P_W(p) << "x" << P_H(p) << "@" << P_FPS(p) << " " << fmtName(P_FMT(p));
    return o.str();
}

std::vector<std::shared_ptr<ob::VideoStreamProfile>> videoProfiles(const std::shared_ptr<ob::StreamProfileList> &l) {
    std::vector<std::shared_ptr<ob::VideoStreamProfile>> out;
    if(!l) return out;
    for(uint32_t i = 0; i < L_COUNT(l); ++i) {
        auto p = l->getProfile(i);
        if(p && p->is<ob::VideoStreamProfile>()) out.push_back(p->as<ob::VideoStreamProfile>());
    }
    return out;
}

std::string listStr(const std::vector<std::shared_ptr<ob::VideoStreamProfile>> &ps) {
    std::set<std::string> uniq;
    for(auto &p: ps) uniq.insert(profStr(p));
    std::ostringstream o;
    bool first = true;
    for(auto &s: uniq) { o << (first ? "" : ", ") << s; first = false; }
    return uniq.empty() ? "(none)" : o.str();
}

// What to ask a sensor for: an exact size (w > 0) or the best it offers (w == 0), at a rate, in one of
// the formats in order of preference.
struct Want {
    int                   w = 0, h = 0, fps = 0;
    std::vector<OBFormat> formats;
    bool                  preferHd = false;  // colour: 1280x720, then the largest 16:9, then the largest
    bool                  nearestFps = false;  // auto only: the lowest rate above fps when fps is not offered
};

std::shared_ptr<ob::VideoStreamProfile> pickProfile(const std::vector<std::shared_ptr<ob::VideoStreamProfile>> &ps, const Want &w,
                                                    std::string &how) {
    auto fmtRank = [&](OBFormat f) -> int {
        for(size_t i = 0; i < w.formats.size(); ++i)
            if(w.formats[i] == f) return int(i);
        return -1;
    };
    if(w.w > 0) {
        std::shared_ptr<ob::VideoStreamProfile> best;
        int bestRank = 1 << 20;
        for(auto &p: ps) {
            int r = fmtRank(P_FMT(p));
            if(int(P_W(p)) == w.w && int(P_H(p)) == w.h && int(P_FPS(p)) == w.fps && r >= 0 && r < bestRank) { best = p; bestRank = r; }
        }
        how = best ? "as asked" : "";
        return best;
    }
    std::set<int> rates;
    for(auto &p: ps) rates.insert(int(P_FPS(p)));
    std::vector<int> tryRates{w.fps};
    if(w.nearestFps)
        for(int r: rates)
            if(r > w.fps) tryRates.push_back(r);
    for(int fps: tryRates) {
        for(auto f: w.formats) {
            std::shared_ptr<ob::VideoStreamProfile> best;
            long bestScore = -1;
            for(auto &p: ps) {
                if(int(P_FPS(p)) != fps || P_FMT(p) != f) continue;
                long area  = long(P_W(p)) * long(P_H(p));
                long score = area;
                if(w.preferHd) {
                    if(P_W(p) == 1280 && P_H(p) == 720) score += 1L << 40;
                    else if(long(P_W(p)) * 9 == long(P_H(p)) * 16) score += 1L << 39;
                }
                if(score > bestScore) { best = p; bestScore = score; }
            }
            if(best) {
                how = fps == w.fps ? "auto" : "auto, at " + std::to_string(fps) + " fps: " + std::to_string(w.fps) + " is not offered";
                return best;
            }
        }
    }
    how = "";
    return nullptr;
}

// The device properties that say how the scene is lit and exposed, read where the device reports them readable.
// Numeric ids (Orbbec SDK v1's Property.h) so that a header without one of the names still builds.
struct PropSpec {
    int         id;
    const char *name;
    char        type;  // b bool, i int, f float
};
const PropSpec kProps[] = {
    {3, "laser", 'b'},                  // OB_PROP_LASER_BOOL
    {182, "laser_control", 'i'},        // OB_PROP_LASER_CONTROL_INT
    {99, "laser_power_level", 'i'},     // OB_PROP_LASER_POWER_LEVEL_CONTROL_INT
    {2, "ldp", 'b'},                    // OB_PROP_LDP_BOOL (laser protection)
    {6, "flood", 'b'},                  // OB_PROP_FLOOD_BOOL
    {98, "ir_mode_switch", 'i'},        // OB_PROP_SWITCH_IR_MODE_INT (Femto: 0 active, 1 passive IR)
    {2016, "depth_auto_exposure", 'b'}, // OB_PROP_DEPTH_AUTO_EXPOSURE_BOOL
    {2017, "depth_exposure", 'i'},      // OB_PROP_DEPTH_EXPOSURE_INT
    {2025, "ir_auto_exposure", 'b'},    // OB_PROP_IR_AUTO_EXPOSURE_BOOL
    {2026, "ir_exposure", 'i'},         // OB_PROP_IR_EXPOSURE_INT
    {2027, "ir_gain", 'i'},             // OB_PROP_IR_GAIN_INT
    {2000, "color_auto_exposure", 'b'}, // OB_PROP_COLOR_AUTO_EXPOSURE_BOOL
    {2001, "color_exposure", 'i'},      // OB_PROP_COLOR_EXPOSURE_INT
    {75, "depth_precision_level", 'i'}, // OB_PROP_DEPTH_PRECISION_LEVEL_INT
    {176, "depth_unit_flexible", 'f'},  // OB_PROP_DEPTH_UNIT_FLEXIBLE_ADJUSTMENT_FLOAT
    {22, "min_depth", 'i'},             // OB_PROP_MIN_DEPTH_INT
    {23, "max_depth", 'i'},             // OB_PROP_MAX_DEPTH_INT
    {24, "depth_soft_filter", 'b'},     // OB_PROP_DEPTH_SOFT_FILTER_BOOL
    {42, "depth_align_hardware", 'b'},  // OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL
    {14, "depth_mirror", 'b'},          // OB_PROP_DEPTH_MIRROR_BOOL
    {18, "ir_mirror", 'b'},             // OB_PROP_IR_MIRROR_BOOL
    {81, "color_mirror", 'b'},          // OB_PROP_COLOR_MIRROR_BOOL
    {43, "timestamp_offset", 'i'},      // OB_PROP_TIMESTAMP_OFFSET_INT
    {121, "usb_power_state", 'i'},      // OB_PROP_USB_POWER_STATE_INT
    {122, "dc_power_state", 'i'},       // OB_PROP_DC_POWER_STATE_INT
    // docs/adr/0040 amendment 2: the soft filter's parameters, colour controls a synced recording fixes, the LED.
    {40, "depth_max_diff", 'i'},               // OB_PROP_DEPTH_MAX_DIFF_INT (the soft filter's maxDiff)
    {41, "depth_max_speckle_size", 'i'},       // OB_PROP_DEPTH_MAX_SPECKLE_SIZE_INT (its maxSpeckleSize)
    {2002, "color_gain", 'i'},                 // OB_PROP_COLOR_GAIN_INT
    {2003, "color_auto_white_balance", 'b'},   // OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL
    {2004, "color_white_balance", 'i'},        // OB_PROP_COLOR_WHITE_BALANCE_INT
    {2015, "color_power_line_frequency", 'i'}, // OB_PROP_COLOR_POWER_LINE_FREQUENCY_INT
    {2034, "color_hdr", 'b'},                  // OB_PROP_COLOR_HDR_BOOL
    {83, "indicator_light", 'b'},              // OB_PROP_INDICATOR_LIGHT_BOOL
};

const PropSpec *findProp(const std::string &name) {
    for(auto &p: kProps)
        if(name == p.name) return &p;
    return nullptr;
}

// A property's value as JSON, or null when it cannot be read now.
std::string propValueJson(const std::shared_ptr<ob::Device> &dev, int id, char type) {
    std::ostringstream o;
    o.precision(9);
    try {
        auto pid = static_cast<OBPropertyID>(id);
        if(!dev->isPropertySupported(pid, OB_PERMISSION_READ)) return "null";
        if(type == 'b') o << (dev->getBoolProperty(pid) ? "true" : "false");
        else if(type == 'i') o << dev->getIntProperty(pid);
        else o << dev->getFloatProperty(pid);
    } catch(ob::Error &) { return "null"; }
    return o.str();
}

// A property change the recorder made, to be set back when it ends.
struct PropChange {
    int         id;
    std::string name;
    char        type;
    std::string before, after;  // JSON values ("null": could not be read)
    double      beforeNum = 0;
    bool        haveBefore = false;
};

// "label=value,label=value" or a bare "value" (every camera): the value for this camera, or "" when none applies.
std::string perLabel(const std::string &spec, const std::string &label) {
    if(spec.empty()) return "";
    if(spec.find('=') == std::string::npos) return spec;
    std::stringstream ss(spec);
    std::string kv;
    while(std::getline(ss, kv, ',')) {
        auto eq = kv.find('=');
        if(eq != std::string::npos && kv.substr(0, eq) == label) return kv.substr(eq + 1);
    }
    return "";
}

bool parseSyncMode(const std::string &s, OBMultiDeviceSyncMode &m) {
    if(s == "standalone") m = OB_MULTI_DEVICE_SYNC_MODE_STANDALONE;
    else if(s == "free-run") m = OB_MULTI_DEVICE_SYNC_MODE_FREE_RUN;
    else if(s == "primary") m = OB_MULTI_DEVICE_SYNC_MODE_PRIMARY;
    else if(s == "secondary") m = OB_MULTI_DEVICE_SYNC_MODE_SECONDARY;
    else return false;
    return true;
}

// --post-filters: "name:key=value:key=value,name,...". Parsed once to check it; each camera builds its own chain
// (the temporal filter keeps state per camera).
struct FilterSpec {
    std::string                        name;
    std::map<std::string, std::string> kv;
};

bool parseFilters(const std::string &spec, std::vector<FilterSpec> &out, std::string &err) {
    static const std::map<std::string, std::set<std::string>> keys = {
        {"spatial", {"alpha", "diff", "magnitude", "radius"}},  // SpatialAdvancedFilter (Femto default 0.5, 5, 1, 1)
        {"spatial-fast", {"size"}},                              // SpatialFastFilter (median, 3 or 5)
        {"spatial-moderate", {"size", "magnitude", "diff"}},     // SpatialModerateFilter
        {"temporal", {"scale", "weight"}},                       // TemporalFilter (Femto default 0.1, 0.4)
        {"holefill", {"mode"}},                                  // HoleFillingFilter: top | nearest | farthest
        {"threshold", {"min", "max"}},                           // ThresholdFilter, mm
        {"noise", {"max_size", "diff", "type"}},                 // NoiseRemovalFilter (type lut | overall)
        {"edge", {"type", "left", "right", "top", "bottom"}},    // EdgeNoiseRemovalFilter (type mg | mgh | mga | mgc)
        {"decimation", {"scale"}},                               // DecimationFilter: 1..8
    };
    std::stringstream ss(spec);
    std::string item;
    while(std::getline(ss, item, ',')) {
        if(item.empty()) continue;
        std::stringstream is(item);
        std::string part;
        FilterSpec f;
        std::getline(is, f.name, ':');
        auto k = keys.find(f.name);
        if(k == keys.end()) { err = "unknown filter '" + f.name + "'"; return false; }
        while(std::getline(is, part, ':')) {
            auto eq = part.find('=');
            if(eq == std::string::npos) { err = f.name + ": '" + part + "' is not key=value"; return false; }
            std::string key = part.substr(0, eq);
            if(!k->second.count(key)) { err = f.name + ": unknown key '" + key + "'"; return false; }
            f.kv[key] = part.substr(eq + 1);
        }
        out.push_back(f);
    }
    if(out.empty()) { err = "no filter named"; return false; }
    return true;
}

double num(const FilterSpec &f, const std::string &key, double def) {
    auto it = f.kv.find(key);
    return it == f.kv.end() ? def : std::stod(it->second);
}

std::string str(const FilterSpec &f, const std::string &key, const std::string &def) {
    auto it = f.kv.find(key);
    return it == f.kv.end() ? def : it->second;
}

// Builds one camera's filter chain; throws std::invalid_argument on a bad value, ob::Error when the SDK refuses.
std::vector<std::shared_ptr<ob::Filter>> buildFilters(const std::vector<FilterSpec> &specs) {
    std::vector<std::shared_ptr<ob::Filter>> chain;
    for(auto &f: specs) {
        std::shared_ptr<ob::Filter> flt;
        if(f.name == "spatial") {
            auto s = std::make_shared<ob::SpatialAdvancedFilter>();
            OBSpatialAdvancedFilterParams p = s->getFilterParams();
            p.alpha     = float(num(f, "alpha", 0.5));
            p.disp_diff = uint16_t(num(f, "diff", 5));
            p.magnitude = uint8_t(num(f, "magnitude", 1));
            p.radius    = uint16_t(num(f, "radius", 1));
            s->setFilterParams(p);
            flt = s;
        } else if(f.name == "spatial-fast") {
            auto s = std::make_shared<ob::SpatialFastFilter>();
            OBSpatialFastFilterParams p = s->getFilterParams();
            p.size = uint8_t(num(f, "size", 3));
            s->setFilterParams(p);
            flt = s;
        } else if(f.name == "spatial-moderate") {
            auto s = std::make_shared<ob::SpatialModerateFilter>();
            OBSpatialModerateFilterParams p = s->getFilterParams();
            p.size      = uint8_t(num(f, "size", 5));
            p.magnitude = uint8_t(num(f, "magnitude", 1));
            p.disp_diff = uint16_t(num(f, "diff", 5));
            s->setFilterParams(p);
            flt = s;
        } else if(f.name == "temporal") {
            auto s = std::make_shared<ob::TemporalFilter>();
            s->setDiffScale(float(num(f, "scale", 0.1)));
            s->setWeight(float(num(f, "weight", 0.4)));
            flt = s;
        } else if(f.name == "holefill") {
            auto s = std::make_shared<ob::HoleFillingFilter>();
            std::string m = str(f, "mode", "farthest");
            if(m == "top") s->setFilterMode(OB_HOLE_FILL_TOP);
            else if(m == "nearest") s->setFilterMode(OB_HOLE_FILL_NEAREST);
            else if(m == "farthest") s->setFilterMode(OB_HOLE_FILL_FAREST);
            else throw std::invalid_argument("holefill mode is top, nearest or farthest");
            flt = s;
        } else if(f.name == "threshold") {
            auto s = std::make_shared<ob::ThresholdFilter>();
            if(!s->setValueRange(uint16_t(num(f, "min", 0)), uint16_t(num(f, "max", 16000)))) throw std::invalid_argument("threshold min/max refused");
            flt = s;
        } else if(f.name == "noise") {
            auto s = std::make_shared<ob::NoiseRemovalFilter>();
            OBNoiseRemovalFilterParams p = s->getFilterParams();
            p.max_size  = uint16_t(num(f, "max_size", p.max_size));
            p.disp_diff = uint16_t(num(f, "diff", p.disp_diff));
            std::string t = str(f, "type", "");
            if(t == "lut") p.type = OB_NR_LUT;
            else if(t == "overall") p.type = OB_NR_OVERALL;
            else if(!t.empty()) throw std::invalid_argument("noise type is lut or overall");
            s->setFilterParams(p);
            flt = s;
        } else if(f.name == "edge") {
            auto s = std::make_shared<ob::EdgeNoiseRemovalFilter>();
            OBEdgeNoiseRemovalFilterParams p = s->getFilterParams();
            std::string t = str(f, "type", "");
            if(t == "mg") p.type = OB_MG_FILTER;
            else if(t == "mgh") p.type = OB_MGH_FILTER;
            else if(t == "mga") p.type = OB_MGA_FILTER;
            else if(t == "mgc") p.type = OB_MGC_FILTER;
            else if(!t.empty()) throw std::invalid_argument("edge type is mg, mgh, mga or mgc");
            p.marginLeftTh   = uint16_t(num(f, "left", p.marginLeftTh));
            p.marginRightTh  = uint16_t(num(f, "right", p.marginRightTh));
            p.marginTopTh    = uint16_t(num(f, "top", p.marginTopTh));
            p.marginBottomTh = uint16_t(num(f, "bottom", p.marginBottomTh));
            s->setFilterParams(p);
            flt = s;
        } else if(f.name == "decimation") {
            auto s = std::make_shared<ob::DecimationFilter>();
            s->setScaleValue(uint8_t(num(f, "scale", 2)));
            flt = s;
        }
        flt->enable(true);
        chain.push_back(flt);
    }
    return chain;
}

// The device temperature (degrees C), when the device reports it.
bool readTemperature(const std::shared_ptr<ob::Device> &dev, OBDeviceTemperature &t) {
    try {
        if(!dev->isPropertySupported(OB_STRUCT_DEVICE_TEMPERATURE, OB_PERMISSION_READ)) return false;
        uint32_t size = sizeof(t);
        std::memset(&t, 0, sizeof(t));
        dev->getStructuredData(OB_STRUCT_DEVICE_TEMPERATURE, &t, &size);
        return size > 0;
    } catch(ob::Error &) { return false; }
}

std::string temperatureJson(const OBDeviceTemperature &t) {
    std::ostringstream o;
    o.precision(4);
    o << "{\"cpu\":" << t.cpuTemp << ",\"ir\":" << t.irTemp << ",\"laser\":" << t.ldmTemp << ",\"main_board\":" << t.mainBoardTemp << ",\"tec\":" << t.tecTemp
      << ",\"imu\":" << t.imuTemp << ",\"rgb\":" << t.rgbTemp << "}";
    return o.str();
}

std::string readProps(const std::shared_ptr<ob::Device> &dev) {
    std::ostringstream o;
    o.precision(9);
    o << "{";
    bool first = true;
    for(auto &p: kProps) {
        auto id = static_cast<OBPropertyID>(p.id);
        try {
            if(!dev->isPropertySupported(id, OB_PERMISSION_READ)) continue;
            o << (first ? "" : ",") << "\"" << p.name << "\":";
            if(p.type == 'b') o << (dev->getBoolProperty(id) ? "true" : "false");
            else if(p.type == 'i') o << dev->getIntProperty(id);
            else o << dev->getFloatProperty(id);
            first = false;
        } catch(ob::Error &) {
            // Supported but not readable now: say so rather than leave it out unexplained.
            o << (first ? "" : ",") << "\"" << p.name << "\":null";
            first = false;
        }
    }
    o << "}";
    return o.str();
}

struct Cam {
    std::string                  serial, label, dir, uid, fw, conn, name, kind;
    int                          pid = -1;
    std::shared_ptr<ob::Device>   dev;
    std::shared_ptr<ob::Pipeline> pipe;
    std::shared_ptr<ob::Config>   cfg;
    std::shared_ptr<ob::Align>    align;
    std::shared_ptr<ob::VideoStreamProfile> pDepth, pColor, pIr;
    std::map<std::string, std::string>     how;  // stream -> how its profile was chosen
    int                           irEvery = 0;
    const DepthMode              *mode = nullptr;  // the Femto Bolt's depth mode; null for another camera
    std::map<std::string, StreamStats>    stats;
    std::map<std::string, std::ofstream*> idx;
    std::mutex                    m;
    uint64_t                      framesets = 0;
    int                           alignedDone = 0;
    std::string                   syncBefore, syncAfter, props;
    bool                          globalTs = false;
    int                           usbPower = -1, dcPower = -1;
    float                         depthScale = -1.f;   // the first depth frame's value scale (mm per unit)
    uint64_t                      depthScaleChanges = 0;
    // docs/adr/0040 amendment 2
    std::vector<PropChange>       changes;             // properties the recorder set, set back at the end
    OBMultiDeviceSyncConfig       syncBeforeCfg{};
    bool                          syncChanged = false;
    std::string                   syncRole = "keep";
    std::vector<std::shared_ptr<ob::Filter>> filters;  // --post-filters, this camera's own chain
    uint64_t                      filterErrors = 0, filterNoOutput = 0;
    std::atomic<uint64_t>         warmupFramesets{0};
    std::atomic<bool>             anyFrame{false};
    std::ofstream                *tempLog = nullptr;
    std::string                   tempFirst, tempLast;
    std::string                   restoreNote = "nothing changed";
    bool                          started = false;     // its pipeline is running
};

// Sets one property and records its value before and after, so that it can be set back. Throws on refusal.
void setProp(Cam &c, int id, const std::string &name, char type, const std::string &value) {
    auto pid = static_cast<OBPropertyID>(id);
    if(!c.dev->isPropertySupported(pid, OB_PERMISSION_WRITE))
        throw std::runtime_error(name + " (property " + std::to_string(id) + ") is not writable on this device");
    PropChange ch;
    ch.id = id; ch.name = name; ch.type = type;
    ch.before = propValueJson(c.dev, id, type);
    ch.haveBefore = ch.before != "null";
    if(ch.haveBefore) ch.beforeNum = ch.before == "true" ? 1 : ch.before == "false" ? 0 : std::stod(ch.before);
    double v = (value == "true" || value == "on") ? 1 : (value == "false" || value == "off") ? 0 : std::stod(value);
    if(type == 'b') c.dev->setBoolProperty(pid, v != 0);
    else if(type == 'i') c.dev->setIntProperty(pid, int32_t(v));
    else c.dev->setFloatProperty(pid, float(v));
    ch.after = propValueJson(c.dev, id, type);
    c.changes.push_back(ch);
    std::cout << "  set " << name << ": " << ch.before << " -> " << ch.after << std::endl;
}

// --soft-filter*, --prop: applied before streaming. False with the reason printed when one cannot be applied: nothing
// records then, so no camera records with settings nobody chose.
bool applySettings(Cam &c, const Args &a) {
    if(c.kind != "femto-bolt") return true;  // these options are the Femto Bolts'; the DaBai keeps its own settings
    try {
        if(a.softFilter != "keep") setProp(c, 24, "depth_soft_filter", 'b', a.softFilter);
        if(a.softMaxDiff >= 0) setProp(c, 40, "depth_max_diff", 'i', std::to_string(a.softMaxDiff));
        if(a.softSpeckle >= 0) setProp(c, 41, "depth_max_speckle_size", 'i', std::to_string(a.softSpeckle));
        for(auto &kv: a.props) {
            auto eq = kv.find('=');
            std::string name = kv.substr(0, eq), value = kv.substr(eq + 1);
            const PropSpec *p = findProp(name);
            if(p) { setProp(c, p->id, p->name, p->type, value); continue; }
            // A numeric id: its type from the device's own property list.
            int id = std::stoi(name);
            char type = 0;
            for(uint32_t i = 0; i < c.dev->getSupportedPropertyCount(); ++i) {
                OBPropertyItem it = c.dev->getSupportedProperty(i);
                if(int(it.id) != id) continue;
                type = it.type == OB_BOOL_PROPERTY ? 'b' : it.type == OB_INT_PROPERTY ? 'i' : it.type == OB_FLOAT_PROPERTY ? 'f' : 0;
                if(type) name = it.name ? it.name : name;
            }
            if(!type) throw std::runtime_error("property " + std::to_string(id) + " is not a bool, int or float property of this device");
            setProp(c, id, name, type, value);
        }
    } catch(ob::Error &e) {
        std::cerr << "[" << c.label << "] setting refused: " << E_MSG(e) << std::endl;
        return false;
    } catch(std::exception &e) {
        std::cerr << "[" << c.label << "] setting refused: " << e.what() << std::endl;
        return false;
    }
    return true;
}

// Sets back everything applySettings and the sync setup changed, newest first. Records what could not be set back.
void restoreCam(Cam &c) {
    if(c.changes.empty() && !c.syncChanged) return;
    std::string note;
    for(auto it = c.changes.rbegin(); it != c.changes.rend(); ++it) {
        if(!it->haveBefore) { note += it->name + ": no value was read before, left at " + it->after + "; "; continue; }
        try {
            auto pid = static_cast<OBPropertyID>(it->id);
            if(it->type == 'b') c.dev->setBoolProperty(pid, it->beforeNum != 0);
            else if(it->type == 'i') c.dev->setIntProperty(pid, int32_t(it->beforeNum));
            else c.dev->setFloatProperty(pid, float(it->beforeNum));
        } catch(ob::Error &e) { note += it->name + ": " + std::string(E_MSG(e)) + "; "; }
    }
    if(c.syncChanged) {
        try { c.dev->setMultiDeviceSyncConfig(c.syncBeforeCfg); } catch(ob::Error &e) { note += "sync config: " + std::string(E_MSG(e)) + "; "; }
    }
    c.restoreNote = note.empty() ? "restored" : note;
    std::cout << "[" << c.label << "] settings set back: " << c.restoreNote << std::endl;
    c.changes.clear();
    c.syncChanged = false;
}

void sampleTemp(Cam &c, const char *phase) {
    if(!c.tempLog) return;
    OBDeviceTemperature t;
    if(!readTemperature(c.dev, t)) return;
    *c.tempLog << clockNs(CLOCK_MONOTONIC) << ',' << phase << ',' << t.cpuTemp << ',' << t.irTemp << ',' << t.ldmTemp << ',' << t.mainBoardTemp << ','
               << t.tecTemp << ',' << t.imuTemp << ',' << t.rgbTemp << '\n';
    std::string j = temperatureJson(t);
    if(c.tempFirst.empty()) c.tempFirst = j;
    c.tempLast = j;
}

std::atomic<bool> g_recording{false};
int64_t           g_startMono = 0;

void onFrame(Cam &c, Writer &w, const Args &a, const std::string &name, std::shared_ptr<ob::Frame> f, int64_t mono, int64_t real) {
    auto &s = c.stats[name];
    uint64_t seq = s.delivered++;
    int64_t  fi  = int64_t(F_INDEX(f));
    if(s.lastIndex >= 0 && fi != s.lastIndex + 1) {
        s.indexGaps++;
        if(fi > s.lastIndex) s.missedFrames += uint64_t(fi - s.lastIndex - 1);
    }
    s.lastIndex = fi;
    uint64_t dev = F_TS(f), sys = F_SYS(f), glb = 0;
    try { glb = F_GLB(f); } catch(...) {}
    if(s.firstMonoNs == 0) { s.firstMonoNs = mono; s.firstDevUs = dev; }
    s.lastMonoNs = mono; s.lastDevUs = dev;
    if(name == "depth") {
        try {
            float sc = f->as<ob::DepthFrame>()->getValueScale();
            if(c.depthScale < 0) c.depthScale = sc;
            else if(sc != c.depthScale) c.depthScaleChanges++;
        } catch(ob::Error &) {}
    }

    char        fn[64];
    std::string file, note;
    bool        want = true;
    if(name == "ir" && c.irEvery > 1 && (seq % uint64_t(c.irEvery)) != 0) { want = false; note = "ir-every"; }
    if(want) {
        Job j;
        auto vf = f->as<ob::VideoFrame>();
        if(name == "color") {
            snprintf(fn, sizeof fn, "color/%06llu.%s", (unsigned long long)seq, F_FMT(f) == OB_FORMAT_MJPG ? "jpg" : "raw");
        } else {
            snprintf(fn, sizeof fn, "%s/%06llu.png", name.c_str(), (unsigned long long)seq);
            j.png16 = true;
            j.w = int(V_W(vf));
            j.h = int(V_H(vf));
        }
        j.path = c.dir + "/" + fn;
        j.data.assign(F_DATA(f), F_DATA(f) + F_SIZE(f));
        if(j.png16 && j.data.size() < size_t(j.w) * size_t(j.h) * 2) {
            // An 8-bit or short frame cannot be written as 16-bit PNG: keep its bytes as delivered.
            j.png16 = false;
            snprintf(fn, sizeof fn, "%s/%06llu.raw", name.c_str(), (unsigned long long)seq);
            j.path = c.dir + "/" + fn;
        }
        if(w.push(std::move(j))) { file = fn; s.written++; }
        else { s.queueDrops++; note = "writer-queue-full"; }
    } else {
        s.skipped++;
    }
    auto *o = c.idx[name];
    *o << seq << ',' << fi << ',' << dev << ',' << sys << ',' << glb << ',' << mono << ',' << real << ',' << F_SIZE(f) << ',' << file << ',' << note
       << '\n';
    (void)a;
}

// An index row for a frame that produced no file of this stream (a filter chain with no output yet, or an error).
void noteRow(Cam &c, const std::string &name, std::shared_ptr<ob::Frame> f, int64_t mono, int64_t real, const char *note) {
    auto &s = c.stats[name];
    uint64_t seq = s.delivered++;
    s.skipped++;
    uint64_t glb = 0;
    try { glb = F_GLB(f); } catch(...) {}
    *c.idx[name] << seq << ',' << int64_t(F_INDEX(f)) << ',' << F_TS(f) << ',' << F_SYS(f) << ',' << glb << ',' << mono << ',' << real << ",0,," << note << '\n';
}

void onFrameset(Cam &c, Writer &w, const Args &a, std::shared_ptr<ob::FrameSet> fs) {
    int64_t mono = clockNs(CLOCK_MONOTONIC), real = clockNs(CLOCK_REALTIME);
    c.anyFrame = true;
    if(!g_recording) {
        c.warmupFramesets++;  // before the recording starts (warm-up, the secondaries' check): counted, not written
        return;
    }
    std::lock_guard<std::mutex> lk(c.m);
    c.framesets++;
    auto d = fs->getFrame(OB_FRAME_DEPTH), col = fs->getFrame(OB_FRAME_COLOR), ir = fs->getFrame(OB_FRAME_IR);
    if(d) onFrame(c, w, a, "depth", d, mono, real);
    if(d && !c.filters.empty()) {
        // The SDK's host filters on a copy of the stream: depth_filtered/ beside the raw depth, never instead of it.
        std::shared_ptr<ob::Frame> fd = d;
        try {
            for(auto &flt: c.filters) {
                if(!fd) break;
                fd = flt->process(fd);
            }
        } catch(ob::Error &e) {
            if(c.filterErrors++ == 0) std::cerr << "[" << c.label << "] post filter: " << E_MSG(e) << std::endl;
            fd = nullptr;
        }
        if(fd) onFrame(c, w, a, "depth_filtered", fd, mono, real);
        else { c.filterNoOutput++; noteRow(c, "depth_filtered", d, mono, real, "filter-no-output"); }
    }
    if(col) onFrame(c, w, a, "color", col, mono, real);
    if(ir) onFrame(c, w, a, "ir", ir, mono, real);
    // A few depth-aligned-to-colour samples, spread over the recording.
    if(d && col && c.align && c.alignedDone < a.alignedSamples) {
        double t       = (mono - g_startMono) / 1e9;
        double target  = a.seconds * (c.alignedDone + 0.5) / a.alignedSamples;
        if(t >= target) {
            try {
                auto out = c.align->process(fs);
                auto ofs = out ? out->as<ob::FrameSet>() : nullptr;
                auto ad  = ofs ? ofs->getFrame(OB_FRAME_DEPTH) : nullptr;
                if(ad) {
                    auto vf = ad->as<ob::VideoFrame>();
                    char fn[96];
                    uint64_t cseq = c.stats["color"].delivered - 1;
                    snprintf(fn, sizeof fn, "/aligned/%06llu_depth_%ux%u.png", (unsigned long long)cseq, V_W(vf), V_H(vf));
                    writePng16(c.dir + fn, F_DATA(ad), int(V_W(vf)), int(V_H(vf)));
                    snprintf(fn, sizeof fn, "/aligned/%06llu_color.%s", (unsigned long long)cseq, F_FMT(col) == OB_FORMAT_MJPG ? "jpg" : "raw");
                    writeRaw(c.dir + fn, F_DATA(col), F_SIZE(col));
                    std::cout << "[" << c.label << "] aligned sample " << c.alignedDone << " at color seq " << cseq << std::endl;
                }
            } catch(ob::Error &e) {
                std::cerr << "[" << c.label << "] align failed: " << E_MSG(e) << std::endl;
            }
            c.alignedDone++;
        }
    }
}

void writeDepthMode(std::ostream &o, const Cam &c) {
    o.precision(9);
    if(c.mode) {
        const DepthMode &m = *c.mode;
        o << "{\"name\":\"" << m.name << "\",\"width\":" << m.w << ",\"height\":" << m.h << ",\"fps\":" << (c.pDepth ? int(P_FPS(c.pDepth)) : 0)
          << ",\"nominal_fov_deg\":[" << m.hfovDeg << "," << m.vfovDeg << "],\"nominal_range_m\":[" << m.rangeMinM << "," << m.rangeMaxM
          << "],\"exposure_ms\":" << m.exposureMs << ",\"illumination\":\"" << m.illumination
          << "\",\"source\":\"Orbbec Femto Bolt hardware specifications (depth modes table; the Azure Kinect DK's modes)\"}";
    } else {
        o << "{\"name\":\"device\",\"width\":" << (c.pDepth ? int(P_W(c.pDepth)) : 0) << ",\"height\":" << (c.pDepth ? int(P_H(c.pDepth)) : 0)
          << ",\"fps\":" << (c.pDepth ? int(P_FPS(c.pDepth)) : 0)
          << ",\"technology\":\"" << (c.kind == "dabai" ? "structured light (Orbbec DaBai DCW)" : "the device's own") << "\""
          << ",\"illumination\":\"the device's own IR projector (see properties)\"}";
    }
}

void writeCalibrationTo(std::ostream &o, Cam &c, const Args &a) {
    o.precision(9);
    o << "{\n  \"serial\":\"" << jsonEsc(c.serial) << "\",\n  \"label\":\"" << jsonEsc(c.label) << "\",\n  \"device_name\":\"" << jsonEsc(c.name)
      << "\",\n  \"pid\":" << c.pid << ",\n  \"kind\":\"" << c.kind << "\",\n  \"uid\":\"" << jsonEsc(c.uid)
      << "\",\n  \"firmware\":\"" << jsonEsc(c.fw) << "\",\n  \"connection\":\"" << jsonEsc(c.conn) << "\",\n  \"global_timestamp\":" << (c.globalTs ? "true" : "false") << ",\n  \"sdk\":\"" << SDK_GEN << "\",\n  \"usb_power_state\":" << c.usbPower << ",\n  \"dc_power_state\":" << c.dcPower
      << ",\n  \"sync_config_before\":" << (c.syncBefore.empty() ? "null" : c.syncBefore) << ",\n  \"sync_config_used\":" << (c.syncAfter.empty() ? "null" : c.syncAfter)
      << ",\n  \"depth_mode\":";
    writeDepthMode(o, c);
    o << ",\n  \"ir_every\":" << c.irEvery << ",\n  \"properties\":" << (c.props.empty() ? "{}" : c.props);
    // docs/adr/0040 amendment 2: what this recording asked of the device, each value before and after.
    o << ",\n  \"settings\":{\"sync_role\":\"" << c.syncRole << "\",\"sync_changed\":" << (c.syncChanged ? "true" : "false") << ",\"soft_filter\":\""
      << (c.kind == "femto-bolt" ? a.softFilter : std::string("n/a")) << "\",\"warmup_s\":" << a.warmupS << ",\"post_filters\":\"" << jsonEsc(a.postFilters)
      << "\",\"temperature_log\":" << (c.tempLog ? "true" : "false") << ",\"changes\":[";
    for(size_t i = 0; i < c.changes.size(); ++i)
        o << (i ? "," : "") << "{\"name\":\"" << jsonEsc(c.changes[i].name) << "\",\"id\":" << c.changes[i].id << ",\"before\":" << c.changes[i].before
          << ",\"after\":" << c.changes[i].after << ",\"after_start\":" << propValueJson(c.dev, c.changes[i].id, c.changes[i].type) << "}";
    o << "]}";
    o << ",\n  \"profile_choice\":{";
    bool firstHow = true;
    for(auto &kv: c.how) { o << (firstHow ? "" : ",") << "\"" << kv.first << "\":\"" << jsonEsc(kv.second) << "\""; firstHow = false; }
    o << "},\n  \"units\":{\"depth\":\"mm times depth_value_scale_mm in summary.json (1.0 on the Femto Bolt)\",\"extrinsic_trans\":\"mm\",\"timestamps\":\"us (device), ns (host clocks)\"},\n  \"streams\":{";
    std::map<std::string, std::shared_ptr<ob::VideoStreamProfile>> profs;
    auto list = c.cfg->getEnabledStreamProfileList();
    for(uint32_t i = 0; i < L_COUNT(list); ++i) {
        auto p = list->getProfile(i);
        std::string n = P_TYPE(p) == OB_STREAM_DEPTH ? "depth" : P_TYPE(p) == OB_STREAM_COLOR ? "color" : P_TYPE(p) == OB_STREAM_IR ? "ir" : "other";
        if(n == "other") continue;
        profs[n] = p->as<ob::VideoStreamProfile>();
    }
    bool first = true;
    for(auto &kv: profs) {
        auto &p = kv.second;
        o << (first ? "" : ",") << "\n    \"" << kv.first << "\":{\"width\":" << P_W(p) << ",\"height\":" << P_H(p) << ",\"fps\":" << P_FPS(p)
          << ",\"format\":" << int(P_FMT(p)) << ",\"format_name\":\"" << fmtName(P_FMT(p)) << "\",\"intrinsic\":" << intrJson(p->getIntrinsic())
          << ",\"distortion\":" << distJson(p->getDistortion()) << "}";
        first = false;
    }
    o << "\n  },\n  \"extrinsics\":{";
    first = true;
    for(auto &from: profs)
        for(auto &to: profs) {
            if(from.first == to.first) continue;
            try {
                auto e = from.second->getExtrinsicTo(to.second);
                o << (first ? "" : ",") << "\n    \"" << from.first << "_to_" << to.first << "\":" << extrJson(e);
                first = false;
            } catch(ob::Error &) {}
        }
    o << "\n  },\n  \"factory_camera_params\":[";
    try {
        auto pl = c.dev->getCalibrationCameraParamList();
        for(uint32_t i = 0; i < L_COUNT(pl); ++i) {
            auto cp = pl->getCameraParam(i);
            o << (i ? "," : "") << "\n    {\"depthIntrinsic\":" << intrJson(cp.depthIntrinsic) << ",\"rgbIntrinsic\":" << intrJson(cp.rgbIntrinsic)
              << ",\"depthDistortion\":" << distJson(cp.depthDistortion) << ",\"rgbDistortion\":" << distJson(cp.rgbDistortion)
              << ",\"depth_to_rgb\":" << extrJson(cp.transform) << ",\"isMirrored\":" << (cp.isMirrored ? "true" : "false") << "}";
        }
    } catch(ob::Error &e) {
        std::cerr << "[" << c.label << "] calibration list: " << E_MSG(e) << std::endl;
    }
    o << "\n  ]\n}\n";
    (void)a;
}

void writeCalibration(Cam &c, const Args &a) {
    std::ofstream o(c.dir + "/calibration.json");
    writeCalibrationTo(o, c, a);
}

// Reads one opened device's identity, power, sync config (and sets the sync role asked for), global-timestamp support and
// properties into c (c.dev set). Shared by the recorder and the resident service; 9 when the sync configuration asked
// for could not be set, else 0.
int setupCam(Cam &c, const Args &a, const DepthMode *femtoMode, std::map<std::string, std::string> &labels, int i) {
    auto &dev = c.dev;
    auto info = dev->getDeviceInfo();
    c.serial = I_SERIAL(info);
    c.uid    = I_UID(info);
    c.fw     = I_FW(info);
    c.conn   = I_CONN(info);
    c.name   = I_NAME(info);
    c.label  = labels.count(c.serial) ? labels[c.serial] : c.serial;
    try { c.pid = I_PID(info); } catch(ob::Error &) {}
    // A Femto Bolt records in the chosen depth mode; any other camera (the DaBai DCW) in the profiles it offers.
    bool femto = c.name.find("Femto") != std::string::npos;
    c.kind    = femto ? "femto-bolt" : (c.name.find("DaBai") != std::string::npos ? "dabai" : "orbbec");
    c.mode    = femto ? femtoMode : nullptr;

    std::cout << "device " << i << ": " << c.name << " serial=" << c.serial << " label=" << c.label << " kind=" << c.kind << " fw=" << c.fw << " conn=" << c.conn
              << " uid=" << c.uid << " pid=0x" << std::hex << c.pid << std::dec << std::endl;
    // Power: the Femto Bolt's depth module needs more than a USB 3 port's 0.9 A. With too
    // little power the colour camera still streams but the depth module's NVRAM reads as
    // zeros and the depth engine cannot start (retCode 103 / "Failed to get NVRAM data").
    if(femto) {
        try {
            c.usbPower = dev->getIntProperty(OB_PROP_USB_POWER_STATE_INT);
            std::cout << "  usb power state: " << c.usbPower << " (0 none, 1 5V/0.9A, 2 5V/1.5A, 3 5V/3A)" << std::endl;
        } catch(ob::Error &e) { std::cerr << "  usb power state: " << E_MSG(e) << std::endl; }
        try {
            c.dcPower = dev->getIntProperty(OB_PROP_DC_POWER_STATE_INT);
            std::cout << "  dc power state: " << c.dcPower << " (0 none, 1 plugged)" << std::endl;
        } catch(ob::Error &e) { std::cerr << "  dc power state: " << E_MSG(e) << std::endl; }
    }
    // The camera's sync role: --sync-roles by label, else --sync; --sync, --trigger-out and bare delays are
    // for the Femto Bolts, a label names any camera (docs/adr/0040 amendment 2).
    std::string role = perLabel(a.syncRoles, c.label);
    std::string dd = perLabel(a.depthDelays, c.label), cd = perLabel(a.colorDelays, c.label);
    if(!femto) {
        if(a.depthDelays.find('=') == std::string::npos) dd.clear();
        if(a.colorDelays.find('=') == std::string::npos) cd.clear();
    }
    if(role.empty() && femto) role = a.syncMode;
    if(role.empty()) role = "keep";
    bool askedSync = role != "keep" || !dd.empty() || !cd.empty() || (femto && a.triggerOut != "keep");
    try {
        auto sc          = dev->getMultiDeviceSyncConfig();
        c.syncBeforeCfg = sc;
        c.syncBefore    = syncJson(sc);
        std::cout << "  sync config: " << c.syncBefore << " supported bitmap=0x" << std::hex << dev->getSupportedMultiDeviceSyncModeBitmap() << std::dec
                  << std::endl;
        OBMultiDeviceSyncMode m;
        if(role != "keep" && parseSyncMode(role, m)) { sc.syncMode = m; c.syncRole = role; }
        if(!dd.empty()) sc.depthDelayUs = std::stoi(dd);
        if(!cd.empty()) sc.colorDelayUs = std::stoi(cd);
        if(femto && a.triggerOut != "keep") sc.triggerOutEnable = a.triggerOut == "on";
        c.syncAfter = syncJson(sc);
        if(askedSync && c.syncAfter != c.syncBefore && !a.probeOnly && !a.syncReset) {
            dev->setMultiDeviceSyncConfig(sc);
            c.syncChanged = true;
            c.syncAfter   = syncJson(dev->getMultiDeviceSyncConfig());  // what the device took
            std::cout << "  sync config set: " << c.syncAfter << std::endl;
        }
    } catch(ob::Error &e) {
        std::cerr << "  sync config: " << E_MSG(e) << std::endl;
        if(askedSync && !a.probeOnly && !a.syncReset) {
            std::cerr << "refusing to record: [" << c.label << "] the sync configuration asked for could not be set" << std::endl;
            return 9;
        }
    }
    try {
        c.globalTs = dev->isGlobalTimestampSupported();
#ifndef OB_SDK_V1
        if(c.globalTs && !a.probeOnly) dev->enableGlobalTimestamp(true);
#endif
        std::cout << "  global timestamp supported: " << c.globalTs << std::endl;
    } catch(ob::Error &e) {
        std::cerr << "  global timestamp: " << E_MSG(e) << std::endl;
    }
    c.props = readProps(dev);
    std::cout << "  properties: " << c.props << std::endl;
    return 0;
}

bool parseArgs(int argc, char **argv, Args &a) {
    try {
        for(int i = 1; i < argc; ++i) {
            std::string k = argv[i];
            auto        v = [&]() -> std::string {
                if(i + 1 >= argc) throw std::invalid_argument(k + " needs a value");
                return argv[++i];
            };
            if(k == "--out") a.out = v();
            else if(k == "--seconds") a.seconds = std::stod(v());
            else if(k == "--fps") a.fps = std::stoi(v());
            else if(k == "--depth-mode") { a.depthMode = v(); a.depthModeGiven = true; }
            else if(k == "--depth") { if(!parseSize(v(), a.depthW, a.depthH)) throw std::invalid_argument("--depth is WxH"); a.depthGiven = true; }
            else if(k == "--color") { if(!parseSize(v(), a.colorW, a.colorH)) throw std::invalid_argument("--color is WxH"); }
            else if(k == "--ir-every") a.irEvery = std::stoi(v());
            else if(k == "--aligned") a.alignedSamples = std::stoi(v());
            else if(k == "--sync") a.syncMode = v();
            else if(k == "--labels") a.portMap = v();
            else if(k == "--probe") a.probeOnly = true;
            else if(k == "--only") a.only = v();
            else if(k == "--log-dir") a.logDir = v();
            else if(k == "--ignore-power") a.ignorePower = true;
            else if(k == "--min-free-gb") a.minFreeGb = std::stod(v());
            else if(k == "--dabai-fps") a.otherFps = std::stoi(v());
            else if(k == "--dabai-depth") a.otherDepth = v();
            else if(k == "--dabai-color") a.otherColor = v();
            else if(k == "--dabai-ir-every") a.otherIrEvery = std::stoi(v());
            else if(k == "--soft-filter") a.softFilter = v();
            else if(k == "--soft-filter-max-diff") a.softMaxDiff = std::stoi(v());
            else if(k == "--soft-filter-speckle") a.softSpeckle = std::stoi(v());
            else if(k == "--prop") a.props.push_back(v());
            else if(k == "--warmup-s") a.warmupS = std::stod(v());
            else if(k == "--temp-every-s") a.tempEveryS = std::stod(v());
            else if(k == "--sync-roles") a.syncRoles = v();
            else if(k == "--depth-delay-us") a.depthDelays = v();
            else if(k == "--color-delay-us") a.colorDelays = v();
            else if(k == "--trigger-out") a.triggerOut = v();
            else if(k == "--secondary-timeout-s") a.secondaryTimeoutS = std::stod(v());
            else if(k == "--post-filters") a.postFilters = v();
            else if(k == "--sync-reset") a.syncReset = true;
            else { std::cerr << "unknown arg " << k << std::endl; return false; }
        }
    } catch(std::exception &e) {
        std::cerr << "bad arguments: " << e.what() << std::endl;
        return false;
    }
    if(a.out.empty() && !a.probeOnly && !a.syncReset) { std::cerr << "--out required" << std::endl; return false; }
    // docs/adr/0040 amendment 2: every new option checked before any device is touched.
    auto oneOf = [](const std::string &s, std::initializer_list<const char *> ok) {
        for(auto o: ok)
            if(s == o) return true;
        return false;
    };
    if(!oneOf(a.softFilter, {"keep", "on", "off"})) { std::cerr << "--soft-filter is keep, on or off" << std::endl; return false; }
    if(!oneOf(a.triggerOut, {"keep", "on", "off"})) { std::cerr << "--trigger-out is keep, on or off" << std::endl; return false; }
    if(!oneOf(a.syncMode, {"keep", "standalone", "free-run", "primary", "secondary"})) {
        std::cerr << "--sync is keep, standalone, free-run, primary or secondary" << std::endl;
        return false;
    }
    {
        std::stringstream ss(a.syncRoles);
        std::string kv;
        int primaries = 0, secondaries = 0;
        while(std::getline(ss, kv, ',')) {
            auto eq = kv.find('=');
            OBMultiDeviceSyncMode m;
            if(eq == std::string::npos || !parseSyncMode(kv.substr(eq + 1), m)) {
                std::cerr << "--sync-roles is label=mode,... with mode standalone, free-run, primary or secondary (got '" << kv << "')" << std::endl;
                return false;
            }
            primaries += m == OB_MULTI_DEVICE_SYNC_MODE_PRIMARY;
            secondaries += m == OB_MULTI_DEVICE_SYNC_MODE_SECONDARY;
        }
        if(primaries > 1) { std::cerr << "--sync-roles names more than one primary" << std::endl; return false; }
        if(secondaries && !primaries) std::cerr << "note: secondaries but no primary in --sync-roles: they wait for an external trigger" << std::endl;
    }
    for(auto *spec: {&a.depthDelays, &a.colorDelays}) {
        std::stringstream ss(*spec);
        std::string kv;
        while(std::getline(ss, kv, ',')) {
            std::string val = kv.find('=') == std::string::npos ? kv : kv.substr(kv.find('=') + 1);
            if(val.empty() || val.find_first_not_of("0123456789") != std::string::npos) {
                std::cerr << "--depth-delay-us / --color-delay-us are label=microseconds,... or one number (got '" << kv << "')" << std::endl;
                return false;
            }
        }
    }
    for(auto &kv: a.props) {
        auto eq = kv.find('=');
        if(eq == std::string::npos || eq == 0 || eq + 1 == kv.size()) { std::cerr << "--prop is NAME=VALUE (got '" << kv << "')" << std::endl; return false; }
        std::string name = kv.substr(0, eq);
        if(!findProp(name) && name.find_first_not_of("0123456789") != std::string::npos) {
            std::cerr << "--prop " << name << ": not a known property name (calibration.json lists them) nor a numeric id" << std::endl;
            return false;
        }
    }
    if(!a.postFilters.empty()) {
        std::vector<FilterSpec> fs;
        std::string err;
        if(!parseFilters(a.postFilters, fs, err)) { std::cerr << "--post-filters: " << err << std::endl; return false; }
    }
    if(a.warmupS < 0 || a.tempEveryS < 0 || !(a.secondaryTimeoutS > 0) || a.softMaxDiff < -1 || a.softSpeckle < -1) {
        std::cerr << "--warmup-s and --temp-every-s are non-negative, --secondary-timeout-s positive" << std::endl;
        return false;
    }
    if(a.depthGiven && a.depthModeGiven) { std::cerr << "--depth and --depth-mode both set the Femto Bolts' depth resolution: give one" << std::endl; return false; }
    if(a.depthGiven) {
        // The legacy --depth names a mode by its resolution.
        a.depthMode.clear();
        for(auto &m: kDepthModes)
            if(m.w == a.depthW && m.h == a.depthH) a.depthMode = m.name;
        if(a.depthMode.empty()) { std::cerr << "--depth " << a.depthW << "x" << a.depthH << " is no Femto Bolt depth mode" << std::endl; return false; }
    }
    const DepthMode *m = findDepthMode(a.depthMode);
    if(!m) {
        std::cerr << "--depth-mode " << a.depthMode << ": not one of nfov_unbinned, nfov_binned, wfov_binned, wfov_unbinned" << std::endl;
        return false;
    }
    if(!modeAllowsFps(*m, a.fps)) {
        std::cerr << "--fps " << a.fps << " is not offered in " << m->name << " (" << m->w << "x" << m->h << "): " << modeFpsList(*m) << std::endl;
        return false;
    }
    a.depthW = m->w;
    a.depthH = m->h;
    if(a.otherFps < 0 || a.irEvery < 0 || a.otherIrEvery < 0 || !(a.seconds > 0) || a.alignedSamples < 0) {
        std::cerr << "--seconds must be positive; --dabai-fps, --ir-every, --dabai-ir-every and --aligned non-negative" << std::endl;
        return false;
    }
    int w = 0, h = 0;
    if(a.otherDepth != "auto" && !parseSize(a.otherDepth, w, h)) { std::cerr << "--dabai-depth is WxH or auto" << std::endl; return false; }
    if(a.otherColor != "auto" && a.otherColor != "none" && !parseSize(a.otherColor, w, h)) { std::cerr << "--dabai-color is WxH, auto or none" << std::endl; return false; }
    return true;
}

const char *sensorName(OBSensorType t) {
    switch(t) {
    case OB_SENSOR_IR: return "ir";
    case OB_SENSOR_COLOR: return "color";
    case OB_SENSOR_DEPTH: return "depth";
    case OB_SENSOR_ACCEL: return "accel";
    case OB_SENSOR_GYRO: return "gyro";
    case OB_SENSOR_IR_LEFT: return "ir-left";
    case OB_SENSOR_IR_RIGHT: return "ir-right";
    default: return "other";
    }
}

// Every video profile each sensor offers: what a probe prints, so the DaBai's choices are known before a recording.
void printProfiles(const Cam &c) {
    try {
        auto sl = c.dev->getSensorList();
        for(uint32_t s = 0; s < L_COUNT(sl); ++s) {
            auto sensor = sl->getSensor(s);
            std::vector<std::shared_ptr<ob::VideoStreamProfile>> ps;
            try { ps = videoProfiles(sensor->getStreamProfileList()); } catch(ob::Error &e) { std::cerr << "  " << E_MSG(e) << std::endl; }
            std::cout << "  " << sensorName(S_TYPE(sensor)) << " profiles: " << listStr(ps) << std::endl;
        }
    } catch(ob::Error &e) {
        std::cerr << "  sensor list: " << E_MSG(e) << std::endl;
    }
}

// Every property the device reports, with its value and range where readable, the depth sensor's recommended filters
// and the temperature: what a probe prints, so that a setting can be chosen before a recording (docs/adr/0040
// amendment 2).
void printSettingsInfo(const Cam &c) {
    try {
        uint32_t n = c.dev->getSupportedPropertyCount();
        std::cout << "  supported properties: " << n << std::endl;
        for(uint32_t i = 0; i < n; ++i) {
            OBPropertyItem it = c.dev->getSupportedProperty(i);
            const char *perm = it.permission == OB_PERMISSION_READ_WRITE ? "rw" : it.permission == OB_PERMISSION_READ ? "r" : it.permission == OB_PERMISSION_WRITE ? "w" : "-";
            std::cout << "    " << int(it.id) << " " << (it.name ? it.name : "?") << " " << perm;
            bool readable = it.permission == OB_PERMISSION_READ || it.permission == OB_PERMISSION_READ_WRITE;
            try {
                if(it.type == OB_BOOL_PROPERTY && readable) std::cout << " = " << (c.dev->getBoolProperty(it.id) ? "true" : "false");
                else if(it.type == OB_INT_PROPERTY && readable) {
                    auto r = c.dev->getIntPropertyRange(it.id);
                    std::cout << " = " << r.cur << " [" << r.min << ".." << r.max << " step " << r.step << ", default " << r.def << "]";
                } else if(it.type == OB_FLOAT_PROPERTY && readable) {
                    auto r = c.dev->getFloatPropertyRange(it.id);
                    std::cout << " = " << r.cur << " [" << r.min << ".." << r.max << " step " << r.step << ", default " << r.def << "]";
                } else if(it.type == OB_STRUCT_PROPERTY) std::cout << " (struct)";
            } catch(ob::Error &e) { std::cout << " (unreadable: " << E_MSG(e) << ")"; }
            std::cout << std::endl;
        }
    } catch(ob::Error &e) { std::cerr << "  property list: " << E_MSG(e) << std::endl; }
    try {
        auto s = c.dev->getSensor(OB_SENSOR_DEPTH);
        auto fl = s ? s->getRecommendedFilters() : nullptr;
        std::cout << "  recommended depth filters:";
        if(fl)
            for(uint32_t i = 0; i < fl->count(); ++i) {
                auto f = fl->getFilter(i);
                std::cout << " " << f->type() << (f->isEnabled() ? "(on)" : "(off)");
            }
        std::cout << std::endl;
    } catch(ob::Error &e) { std::cerr << "  recommended filters: " << E_MSG(e) << std::endl; }
    OBDeviceTemperature t;
    if(readTemperature(c.dev, t)) std::cout << "  temperature (C): " << temperatureJson(t) << std::endl;
    else std::cout << "  temperature: not reported" << std::endl;
}

// Chooses and enables one camera's streams. False, with the reason and what the sensor offers, when a stream cannot be
// had as asked: nothing starts then, so no camera records with settings nobody chose. The reason goes to *why when
// given (femtod keeps it as the camera's reason, without touching std::cerr, which other threads write to), else to
// stderr (femto-record).
bool configure(Cam &c, const Args &a, std::string *why = nullptr) {
    auto refuse = [&](const std::string &m) {
        if(why) *why = m;
        else std::cerr << m << std::endl;
        return false;
    };
    auto offered = [&](OBSensorType st) {
        std::vector<std::shared_ptr<ob::VideoStreamProfile>> ps;
        try { ps = videoProfiles(c.pipe->getStreamProfileList(st)); } catch(ob::Error &) {}
        return ps;
    };
    auto depthPs = offered(OB_SENSOR_DEPTH), colorPs = offered(OB_SENSOR_COLOR), irPs = offered(OB_SENSOR_IR);
    std::string how;
    Want d, col, ir;
    if(c.mode) {
        d.w = c.mode->w; d.h = c.mode->h; d.fps = a.fps; d.formats = {OB_FORMAT_Y16};
        col.w = a.colorW; col.h = a.colorH; col.fps = a.colorFps > 0 ? a.colorFps : a.fps; col.formats = {OB_FORMAT_MJPG};
        c.irEvery = a.irEvery;
    } else {
        int fps = a.otherFps > 0 ? a.otherFps : a.fps;
        // The DaBai DCW (firmware RD2462) offers depth only packed, as Y11 or Y12 (2026-12-02): Y12 first, for its range.
        // A frame the SDK hands over still packed (fewer than 2 bytes a pixel) is kept as .raw, never misread as PNG.
        d.fps = fps; d.formats = {OB_FORMAT_Y16, OB_FORMAT_Z16, OB_FORMAT_Y12, OB_FORMAT_Y11}; d.nearestFps = true;
        if(a.otherDepth != "auto") parseSize(a.otherDepth, d.w, d.h);
        col.fps = fps; col.formats = {OB_FORMAT_MJPG, OB_FORMAT_YUYV, OB_FORMAT_RGB}; col.preferHd = true; col.nearestFps = true;
        if(a.otherColor != "auto" && a.otherColor != "none") parseSize(a.otherColor, col.w, col.h);
        c.irEvery = a.otherIrEvery;
    }
    c.pDepth = pickProfile(depthPs, d, how);
    if(!c.pDepth) {
        std::ostringstream m;
        m << "[" << c.label << "] no depth profile " << (d.w ? std::to_string(d.w) + "x" + std::to_string(d.h) : std::string("(auto)")) << " at " << d.fps
          << " fps; the depth sensor offers: " << listStr(depthPs);
        return refuse(m.str());
    }
    c.how["depth"] = how;
    bool wantColor = c.mode || a.otherColor != "none";
    if(wantColor) {
        c.pColor = pickProfile(colorPs, col, how);
        if(!c.pColor) {
            std::ostringstream m;
            m << "[" << c.label << "] no colour profile " << (col.w ? std::to_string(col.w) + "x" + std::to_string(col.h) : std::string("(auto)")) << " at " << col.fps
              << " fps; the colour sensor offers: " << listStr(colorPs) << " (--dabai-color none records without colour)";
            return refuse(m.str());
        }
        c.how["color"] = how;
    }
    if(c.irEvery > 0) {
        ir.w = int(P_W(c.pDepth)); ir.h = int(P_H(c.pDepth)); ir.fps = int(P_FPS(c.pDepth)); ir.formats = {OB_FORMAT_Y16, OB_FORMAT_Y8};
        c.pIr = pickProfile(irPs, ir, how);
        if(!c.pIr) {
            std::ostringstream m;
            m << "[" << c.label << "] no IR profile " << ir.w << "x" << ir.h << " at " << ir.fps << " fps beside depth; the IR sensor offers: " << listStr(irPs)
              << (c.mode ? " (--ir-every 0 records without IR)" : " (--dabai-ir-every 0 records without IR)");
            return refuse(m.str());
        }
        c.how["ir"] = how;
    }
    c.cfg->enableStream(c.pDepth);
    if(c.pColor) c.cfg->enableStream(c.pColor);
    if(c.pIr) c.cfg->enableStream(c.pIr);
    std::cout << "[" << c.label << "] depth " << profStr(c.pDepth) << (c.mode ? std::string(" (") + c.mode->name + ")" : std::string(""))
              << ", colour " << (c.pColor ? profStr(c.pColor) : std::string("off")) << ", IR " << (c.pIr ? profStr(c.pIr) + " every " + std::to_string(c.irEvery) : std::string("off"))
              << std::endl;
    return true;
}
#endif  // FEMTOD_NO_SDK

}  // namespace

#ifndef FEMTOD_NO_SDK
int recordMain(int argc, char **argv) {
    Args a;
    if(!parseArgs(argc, argv, a)) return 2;
    std::map<std::string, std::string> labels;
    {
        std::stringstream ss(a.portMap);
        std::string       kv;
        while(std::getline(ss, kv, ',')) {
            auto eq = kv.find('=');
            if(eq != std::string::npos) labels[kv.substr(0, eq)] = kv.substr(eq + 1);
        }
    }
    const DepthMode *femtoMode = findDepthMode(a.depthMode);
    try {
        ob::Context::setLoggerSeverity(OB_LOG_SEVERITY_WARN);
        if(!a.logDir.empty()) ob::Context::setLoggerToFile(OB_LOG_SEVERITY_DEBUG, a.logDir.c_str());
        ob::Context ctx;
        auto        list = ctx.queryDeviceList();
        std::cout << "sdk " << SDK_GEN << ", devices: " << DL_COUNT(list) << std::endl;
        Writer w(400, 3);  // before the cameras: it outlives every pipeline that could still push a frame to it
        std::vector<std::unique_ptr<Cam>> cams;
        // On every way out of this block (normal end, refusals, SDK errors) any pipeline still running is stopped and
        // whatever a camera's settings were changed to is set back: the guard goes before the cameras, the writer and
        // the context.
        struct RestoreGuard {
            std::vector<std::unique_ptr<Cam>> &cams;
            ~RestoreGuard() {
                g_recording = false;
                for(auto &cp: cams) {
                    if(!cp) continue;
                    if(cp->started) {
                        try { cp->pipe->stop(); } catch(...) {}
                        cp->started = false;
                    }
                    restoreCam(*cp);
                }
            }
        } restoreGuard{cams};
        std::set<std::string> seen;
        for(uint32_t i = 0; i < DL_COUNT(list); ++i) {
            {
                std::string sn = DL_SERIAL(list, i);
                std::string lb = labels.count(sn) ? labels[sn] : sn;
                seen.insert(sn);
                if(!labels.empty() && !labels.count(sn)) {
                    // Not one of ours (the DaBai unless --labels names it: its colour is teleop-camerahost's): never open it.
                    std::cout << "device " << i << ": serial=" << sn << " not in --labels, not opened" << std::endl;
                    continue;
                }
                if(!a.only.empty() && a.only != lb && a.only != sn) {
                    std::cout << "device " << i << ": serial=" << sn << " label=" << lb << " skipped, not opened (--only " << a.only << ")" << std::endl;
                    continue;
                }
            }
            std::unique_ptr<Cam> c(new Cam);
            c->dev = list->getDevice(i);
            int setupErr = setupCam(*c, a, femtoMode, labels, int(i));
            if(setupErr) return setupErr;
            if(a.probeOnly) {
                printProfiles(*c);
                printSettingsInfo(*c);
            }
            cams.push_back(std::move(c));
        }
        if(a.syncReset) {
            // The state every Femto Bolt was found in on 2026-12-01 (calibration.json sync_config_before).
            int bad = 0;
            for(auto &cp: cams) {
                if(cp->kind != "femto-bolt") continue;
                try {
                    OBMultiDeviceSyncConfig sc = cp->dev->getMultiDeviceSyncConfig();
                    sc.syncMode             = OB_MULTI_DEVICE_SYNC_MODE_STANDALONE;
                    sc.depthDelayUs         = 0;
                    sc.colorDelayUs         = 0;
                    sc.trigger2ImageDelayUs = 0;
                    sc.triggerOutEnable     = true;
                    sc.triggerOutDelayUs    = 0;
                    sc.framesPerTrigger     = 1;
                    cp->dev->setMultiDeviceSyncConfig(sc);
                    std::cout << "[" << cp->label << "] sync reset: " << syncJson(cp->dev->getMultiDeviceSyncConfig()) << std::endl;
                } catch(ob::Error &e) {
                    std::cerr << "[" << cp->label << "] sync reset failed: " << E_MSG(e) << std::endl;
                    bad++;
                }
            }
            return bad ? 1 : 0;
        }
        // Every camera --labels names must be here: a missing one stops the run before anything records, never a
        // recording with a camera silently left out.
        int missing = 0;
        for(auto &kv: labels)
            if(!seen.count(kv.first) && (a.only.empty() || a.only == kv.first || a.only == kv.second)) {
                std::cerr << "camera " << kv.second << " (serial " << kv.first << ") is not connected (or not answering the SDK)" << std::endl;
                missing++;
            }
        // Depth needs DC 12 V or USB-C 5 V/3 A (Orbbec's datasheet). Measured 2026-11-25 on the
        // robot: both cameras reported 5 V/0.9 A and no DC, and the depth module's NVRAM read as
        // all zeros (SDK v1: depth engine retCode 103; SDK v2: "Failed to get NVRAM data").
        int underpowered = 0;
        for(auto &cp: cams)
            if(cp->usbPower >= 0 && cp->usbPower < 3 && cp->dcPower == 0) {
                std::cerr << "[" << cp->label << "] UNDERPOWERED: usb power state " << cp->usbPower << ", no DC; depth will not start" << std::endl;
                underpowered++;
            }
        if(a.probeOnly) return (cams.empty() || underpowered || missing) ? 1 : 0;
        if(missing) {
            std::cerr << "refusing to record: " << missing << " camera(s) named in --labels missing" << std::endl;
            return 5;
        }
        if(underpowered && !a.ignorePower) {
            std::cerr << "refusing to record: plug in the cameras' DC 12 V supplies (or a 5 V/3 A USB-C source), or pass --ignore-power" << std::endl;
            return 4;
        }
        if(cams.empty()) { std::cerr << "no devices" << std::endl; return 1; }

        std::vector<FilterSpec> filterSpecs;
        if(!a.postFilters.empty()) {
            std::string err;
            parseFilters(a.postFilters, filterSpecs, err);  // checked in parseArgs
        }
        for(auto &cp: cams) {
            Cam &c = *cp;
            if(!applySettings(c, a)) {
                std::cerr << "refusing to record: [" << c.label << "] a setting asked for could not be applied (above)" << std::endl;
                return 9;
            }
            c.pipe = std::make_shared<ob::Pipeline>(c.dev);
            c.cfg  = std::make_shared<ob::Config>();
            if(!configure(c, a)) {
                std::cerr << "refusing to record: [" << c.label << "] cannot stream as asked (above)" << std::endl;
                return 6;
            }
            if(!filterSpecs.empty() && c.pDepth && (P_FMT(c.pDepth) == OB_FORMAT_Y16 || P_FMT(c.pDepth) == OB_FORMAT_Z16)) {
                try {
                    c.filters = buildFilters(filterSpecs);
                } catch(ob::Error &e) {
                    std::cerr << "refusing to record: [" << c.label << "] --post-filters: " << E_MSG(e) << std::endl;
                    return 9;
                } catch(std::exception &e) {
                    std::cerr << "refusing to record: [" << c.label << "] --post-filters: " << e.what() << std::endl;
                    return 9;
                }
            }
        }
        for(auto &cp: cams) {
            Cam &c = *cp;
            c.dir  = a.out + "/" + c.label;
            std::vector<std::string> streams{"depth", "color", "ir"};
            if(!c.filters.empty()) streams.push_back("depth_filtered");
            for(auto &s: streams) mkdirs(c.dir + "/" + s);
            mkdirs(c.dir + "/aligned");
            for(auto &s: streams) {
                c.idx[s] = new std::ofstream(c.dir + "/index_" + s + ".csv");
                *c.idx[s] << "seq,sdk_index,device_ts_us,system_ts_us,global_ts_us,host_mono_ns,host_realtime_ns,bytes,file,note\n";
            }
            OBDeviceTemperature t;
            if(a.tempEveryS > 0 && readTemperature(c.dev, t)) {
                c.tempLog = new std::ofstream(c.dir + "/temperature.csv");
                *c.tempLog << "host_mono_ns,phase,cpu_c,ir_c,laser_c,main_board_c,tec_c,imu_c,rgb_c\n";
                sampleTemp(c, "before");
            }
            c.cfg->setFrameAggregateOutputMode(OB_FRAME_AGGREGATE_OUTPUT_ANY_SITUATION);
            try { c.pipe->enableFrameSync(); } catch(ob::Error &e) { std::cerr << "frame sync: " << E_MSG(e) << std::endl; }
            if(c.pColor) c.align = std::make_shared<ob::Align>(OB_STREAM_COLOR);
        }
        // Secondaries start first and the primary last, so that every secondary is waiting for the first trigger
        // (Microsoft's and Orbbec's multi-camera guides).
        std::vector<Cam *> order;
        for(auto &cp: cams)
            if(cp->syncRole == "secondary") order.push_back(cp.get());
        for(auto &cp: cams)
            if(cp->syncRole != "secondary") order.push_back(cp.get());
        g_startMono = clockNs(CLOCK_MONOTONIC);
        for(Cam *c: order) {
            c->pipe->start(c->cfg, [c, &w, &a](std::shared_ptr<ob::FrameSet> fs) { onFrameset(*c, w, a, fs); });
            c->started = true;
            // Starting the stream switches the Femto Bolt's soft filter back on (2026-12-02: "off" set before the start
            // read true after it, and B1 and B2 were filtered alike), so a chosen state is set again now;
            // calibration.json's after_start, written next, is the check. Property 24 is OB_PROP_DEPTH_SOFT_FILTER_BOOL.
            if(c->kind == "femto-bolt" && a.softFilter != "keep") {
                try { c->dev->setBoolProperty(static_cast<OBPropertyID>(24), a.softFilter == "on"); }
                catch(ob::Error &e) { std::cerr << "[" << c->label << "] soft filter after start refused: " << E_MSG(e) << std::endl; }
            }
            std::cout << "[" << c->label << "] started" << (c->syncRole != "keep" ? " (sync " + c->syncRole + ")" : std::string()) << std::endl;
            writeCalibration(*c, a);
        }
        auto since = [](std::chrono::steady_clock::time_point t) { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count(); };
        // A secondary that delivers nothing has no trigger: say so and stop, never a recording with a camera silent.
        if(order.front()->syncRole == "secondary") {
            auto ts = std::chrono::steady_clock::now();
            auto waiting = [&]() {
                for(auto &cp: cams)
                    if(cp->syncRole == "secondary" && !cp->anyFrame) return true;
                return false;
            };
            while(waiting() && since(ts) < a.secondaryTimeoutS) std::this_thread::sleep_for(std::chrono::milliseconds(100));
            int silent = 0;
            for(auto &cp: cams)
                if(cp->syncRole == "secondary" && !cp->anyFrame) {
                    std::cerr << "[" << cp->label << "] secondary: no frame in " << a.secondaryTimeoutS
                              << " s: no trigger (is its sync cable in the hub, and is the primary streaming?)" << std::endl;
                    silent++;
                }
            if(silent) {
                std::cerr << "refusing to record: " << silent << " secondary camera(s) got no trigger" << std::endl;
                return 8;
            }
        }
        if(a.warmupS > 0) {
            std::cout << "warming up for " << a.warmupS << " s: streaming, nothing written (frames counted in summary.json)" << std::endl;
            auto tw = std::chrono::steady_clock::now();
            double nextTemp = a.tempEveryS, nextLog = 60;
            while(since(tw) < a.warmupS) {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                if(a.tempEveryS > 0 && since(tw) >= nextTemp) {
                    for(auto &cp: cams) sampleTemp(*cp, "warmup");
                    nextTemp += a.tempEveryS;
                }
                if(since(tw) >= nextLog) {
                    for(auto &cp: cams)
                        std::cout << "[" << cp->label << "] warm-up t=" << int(since(tw)) << "s framesets=" << cp->warmupFramesets
                                  << (cp->tempLast.empty() ? std::string() : " temperature " + cp->tempLast) << std::endl;
                    nextLog += 60;
                }
            }
        }
        g_startMono = clockNs(CLOCK_MONOTONIC);
        g_recording = true;
        auto t0     = std::chrono::steady_clock::now();
        int  tick   = 0;
        double nextTemp = 0;
        std::string stoppedEarly;
        while(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < a.seconds) {
            if(a.tempEveryS > 0 && since(t0) >= nextTemp) {
                for(auto &cp: cams) sampleTemp(*cp, "record");
                nextTemp += a.tempEveryS;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            double free = freeGb(a.out);
            if(free >= 0 && free < a.minFreeGb) {
                std::ostringstream why;
                why.precision(3);
                why << "free space " << free << " GB fell below " << a.minFreeGb << " GB after " << tick / 2 << " s";
                stoppedEarly = why.str();
                std::cerr << "STOPPING EARLY: " << stoppedEarly << std::endl;
                break;
            }
            if(++tick % 20 == 0) {
                for(auto &cp: cams) {
                    std::lock_guard<std::mutex> lk(cp->m);
                    std::cout << "[" << cp->label << "] t=" << tick / 2 << "s framesets=" << cp->framesets;
                    for(auto &kv: cp->stats) std::cout << " " << kv.first << "=" << kv.second.delivered << "(miss " << kv.second.missedFrames << ", qdrop " << kv.second.queueDrops << ")";
                    std::cout << std::endl;
                }
            }
        }
        g_recording = false;
        for(auto &cp: cams) sampleTemp(*cp, "after");
        for(auto &cp: cams) {
            cp->pipe->stop();
            cp->started = false;
        }
        w.finish();
        for(auto &cp: cams) restoreCam(*cp);  // before summary.json, which says whether it worked
        std::ofstream sum(a.out + "/summary.json");
        sum.precision(9);
        sum << "{\"seconds\":" << a.seconds << ",\"stopped_early\":" << (stoppedEarly.empty() ? std::string("null") : "\"" + jsonEsc(stoppedEarly) + "\"")
            << ",\"min_free_gb\":" << a.minFreeGb << ",\"fps\":" << a.fps << ",\"depth_mode\":\"" << femtoMode->name << "\",\"ir_every\":" << a.irEvery
            << ",\"warmup_s\":" << a.warmupS << ",\"soft_filter\":\"" << a.softFilter << "\",\"post_filters\":\"" << jsonEsc(a.postFilters)
            << "\",\"sync_roles\":\"" << jsonEsc(a.syncRoles) << "\",\"writer_failures\":" << w.failures() << ",\"writer_max_queue\":" << w.maxDepth() << ",\"cameras\":{";
        bool firstCam = true;
        int  oddScale = 0;
        for(auto &cp: cams) {
            for(auto &kv: cp->idx) { kv.second->flush(); delete kv.second; }
            if(cp->tempLog) { cp->tempLog->flush(); delete cp->tempLog; cp->tempLog = nullptr; }
            sum << (firstCam ? "" : ",") << "\n \"" << cp->label << "\":{\"serial\":\"" << cp->serial << "\",\"kind\":\"" << cp->kind << "\",\"framesets\":" << cp->framesets
                << ",\"warmup_framesets\":" << cp->warmupFramesets << ",\"sync_role\":\"" << cp->syncRole << "\",\"settings_restored\":\"" << jsonEsc(cp->restoreNote)
                << "\",\"temperature_first\":" << (cp->tempFirst.empty() ? "null" : cp->tempFirst) << ",\"temperature_last\":" << (cp->tempLast.empty() ? "null" : cp->tempLast)
                << ",\"post_filter_errors\":" << cp->filterErrors << ",\"post_filter_no_output\":" << cp->filterNoOutput
                << ",\"depth_value_scale_mm\":" << (cp->depthScale < 0 ? std::string("null") : std::to_string(cp->depthScale))
                << ",\"depth_value_scale_changes\":" << cp->depthScaleChanges << ",\"ir_every\":" << cp->irEvery << ",\"profiles\":{\"depth\":\""
                << (cp->pDepth ? profStr(cp->pDepth) : "") << "\",\"color\":\"" << (cp->pColor ? profStr(cp->pColor) : "off") << "\",\"ir\":\""
                << (cp->pIr ? profStr(cp->pIr) : "off") << "\"},\"streams\":{";
            if(cp->depthScale >= 0 && (cp->depthScale != 1.f || cp->depthScaleChanges)) {
                std::cerr << "[" << cp->label << "] NOTE: depth values are " << cp->depthScale << " mm per unit (" << cp->depthScaleChanges
                          << " changes): multiply by depth_value_scale_mm" << std::endl;
                oddScale++;
            }
            bool first = true;
            for(auto &kv: cp->stats) {
                auto &s = kv.second;
                sum << (first ? "" : ",") << "\"" << kv.first << "\":{\"delivered\":" << s.delivered << ",\"written\":" << s.written << ",\"skipped\":" << s.skipped
                    << ",\"queue_drops\":" << s.queueDrops << ",\"index_gaps\":" << s.indexGaps << ",\"missed_frames\":" << s.missedFrames
                    << ",\"first_device_ts_us\":" << s.firstDevUs << ",\"last_device_ts_us\":" << s.lastDevUs << ",\"first_host_mono_ns\":" << s.firstMonoNs
                    << ",\"last_host_mono_ns\":" << s.lastMonoNs << "}";
                first = false;
                std::cout << "[" << cp->label << "] " << kv.first << ": delivered " << s.delivered << ", written " << s.written << ", skipped " << s.skipped
                          << ", queue drops " << s.queueDrops << ", missed (sdk index gaps) " << s.missedFrames << std::endl;
            }
            sum << "}}";
            firstCam = false;
        }
        sum << "}}\n";
        std::cout << "writer failures " << w.failures() << ", max queue " << w.maxDepth() << std::endl;
        (void)oddScale;
        if(!stoppedEarly.empty()) return 7;
        return w.failures() ? 3 : 0;
    } catch(ob::Error &e) {
        std::cerr << "ob::Error: " << E_MSG(e) << std::endl;
        return 1;
    }
}
#endif  // FEMTOD_NO_SDK

// =====================================================================================================================
// femtod: --serve, the resident Femto Bolt service (docs/femtod-protocol.md, the contract; docs/adr/0040 amendment 5).
//
// One process owns both Femto Bolts. Threads:
//   - the IO thread: poll() over the control socket, the colour taps and an eventfd; status, job requests, tap sends;
//   - one source per camera: the SDK's callback thread (or the replay thread), which copies each frame once into a
//     preallocated slot and links it into the camera's ring;
//   - the camera manager (SDK build): opens each camera, retries every second, restarts a stalled one;
//   - a job thread and its writers, only while a still or record runs.
// The frame path allocates nothing per frame: slots come from per-camera pools sized at open (a slot grows only when a
// frame is larger than any it held before), and the ring, the colour history and the taps hand out references to them.
// =====================================================================================================================
namespace femtod {

const char *kVersion = "femtod 1";

int64_t monoNs() { return clockNs(CLOCK_MONOTONIC); }
int64_t threadCpuNs() { return clockNs(CLOCK_THREAD_CPUTIME_ID); }

std::atomic<bool> g_stop{false};
std::atomic<bool> g_sourceFailed{false};  // the camera manager ended before g_stop: the service exits 1
int               g_wakeFd = -1;  // eventfd: wakes the IO thread (new colour frame, a job result, a signal)
void wakeIo() {
    uint64_t one = 1;
    ssize_t  r   = write(g_wakeFd, &one, sizeof one);
    (void)r;
}
void onSignal(int) {
    g_stop = true;
    if(g_wakeFd >= 0) wakeIo();
}

// Heap allocations made on a frame path (the source's push*, the tap's dispatch and send), counted by this binary's
// operator new (end of file) while a CountAllocs is alive on the calling thread: status's frame_path_allocs, which the
// tests require to stay at zero once the pools exist (no per-frame allocation).
std::atomic<uint64_t> g_frameAllocs{0};
thread_local int      t_countAllocs = 0;
struct CountAllocs {
    CountAllocs() { ++t_countAllocs; }
    ~CountAllocs() { --t_countAllocs; }
};

std::string trim(const std::string &s) {
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}
bool toInt(const std::string &s, int &v) {
    if(s.empty()) return false;
    char *e = nullptr;
    errno   = 0;
    long x  = strtol(s.c_str(), &e, 10);
    if(errno || *e || x < INT_MIN || x > INT_MAX) return false;
    v = int(x);
    return true;
}
bool toDouble(const std::string &s, double &v) {
    if(s.empty()) return false;
    char *e = nullptr;
    errno   = 0;
    v       = strtod(s.c_str(), &e);
    return !errno && !*e && std::isfinite(v);
}
std::string fmtD(double v, int prec = 6) {
    if(!std::isfinite(v)) return "null";
    char b[64];
    snprintf(b, sizeof b, "%.*g", prec, v);
    return b;
}

// ---- config (docs/femtod-protocol.md section 6) ---------------------------------------------------------------------
struct Config {
    std::vector<std::pair<std::string, std::string>> labels{{"CL8K14101J3", "left"}, {"CL8K14101EY", "right"}};  // serial, label
    std::string labelsText = "CL8K14101J3=left,CL8K14101EY=right";
    std::string depthMode  = "wfov_binned";
    int         depthFps = 5, colorFps = 30, colorW = 1280, colorH = 720;
    // The ring's length: `auto` (the default, -1) holds kStillRing depth frames at depth_fps, a full still of the 70 frames
    // the accuracy gate needs at 5 fps plus a margin (15 s at 5 fps, 5 s at 15, 2.5 s at 30); a number of seconds overrides.
    static const int kStillRing = 75;
    double      ringS      = -1;
    double      ringSEff() const { return ringS > 0 ? ringS : double(kStillRing) / double(depthFps); }
    size_t      ringCap() const { return std::max<size_t>(2, size_t(std::ceil(ringSEff() * depthFps - 1e-9))); }
    std::string softFilter = "keep";
    int         softMaxDiff = -1, softSpeckle = -1;  // -1 keep
    std::vector<std::string> props;                  // prop.<NAME> = value, as NAME=value
    std::string syncRoles, depthDelays;
    int         pngLevel = 1;
    double      motionLagS = 0.4, motionPixelMm = 20;
    double      motionMeanMm = -1, motionChangedFrac = -1;  // unset: no pre-request frames
    double      minFreeGb     = 3.5;
    double      minFreeTmpfsMb = 256;  // on a tmpfs dir= (/dev/shm): this much free after the job's estimate (onTmpfs)
    std::string recordingsDir = "/home/jetson/recordings/depth";
    int         writerThreads = 3;
    // Additions (docs/femtod-protocol.md section 6, femtod's own): who owns what the root service writes, and the tap's
    // stamp (section 3).
    std::string user     = "jetson";
    std::string tapStamp = "envelope";  // envelope | global | host
    std::string source;                 // where it was read from
};

bool parseLabels(const std::string &v, std::vector<std::pair<std::string, std::string>> &out, std::string &err) {
    out.clear();
    std::stringstream ss(v);
    std::string       kv;
    std::set<std::string> seen;
    while(std::getline(ss, kv, ',')) {
        kv      = trim(kv);
        auto eq = kv.find('=');
        if(eq == std::string::npos || eq == 0 || eq + 1 == kv.size()) { err = "labels is serial=label,... (got '" + kv + "')"; return false; }
        std::string label = kv.substr(eq + 1);
        for(char ch: label)
            if(!(isalnum((unsigned char)ch) || ch == '-' || ch == '_')) { err = "a label is letters, digits, - and _ (got '" + label + "')"; return false; }
        if(!seen.insert(label).second) { err = "label '" + label + "' given twice"; return false; }
        out.emplace_back(kv.substr(0, eq), label);
    }
    if(out.empty()) { err = "labels names no camera"; return false; }
    return true;
}

bool loadConfig(const std::string &path, bool mustExist, Config &c, std::string &err) {
    std::ifstream in(path);
    if(!in) {
        if(mustExist) { err = "cannot read " + path; return false; }
        c.source = "defaults (" + path + " not found)";
    } else {
        c.source = path;
        std::string line;
        int         ln = 0;
        std::set<std::string> seen;
        while(std::getline(in, line)) {
            ++ln;
            auto hash = line.find('#');
            if(hash != std::string::npos) line = line.substr(0, hash);
            line = trim(line);
            if(line.empty()) continue;
            auto eq = line.find('=');
            auto where = path + ":" + std::to_string(ln) + ": ";
            if(eq == std::string::npos) { err = where + "not key = value"; return false; }
            std::string k = trim(line.substr(0, eq)), v = trim(line.substr(eq + 1));
            if(!seen.insert(k).second) { err = where + k + " given twice"; return false; }
            bool ok = true;
            if(k == "labels") { c.labelsText = v; ok = parseLabels(v, c.labels, err); }
            else if(k == "depth_mode") c.depthMode = v;
            else if(k == "depth_fps") ok = toInt(v, c.depthFps);
            else if(k == "color_fps") ok = toInt(v, c.colorFps);
            else if(k == "color") ok = parseSize(v, c.colorW, c.colorH);
            else if(k == "ring_s") { if(v == "auto") c.ringS = -1; else ok = toDouble(v, c.ringS) && c.ringS > 0; }
            else if(k == "soft_filter") c.softFilter = v;
            else if(k == "soft_max_diff") ok = v == "keep" ? (c.softMaxDiff = -1, true) : toInt(v, c.softMaxDiff);
            else if(k == "soft_speckle") ok = v == "keep" ? (c.softSpeckle = -1, true) : toInt(v, c.softSpeckle);
            else if(k.compare(0, 5, "prop.") == 0 && k.size() > 5) { if(v != "keep") c.props.push_back(k.substr(5) + "=" + v); }
            else if(k == "sync_roles") c.syncRoles = v;
            else if(k == "depth_delay_us") c.depthDelays = v;
            else if(k == "png_level") ok = toInt(v, c.pngLevel);
            else if(k == "motion_lag_s") ok = toDouble(v, c.motionLagS);
            else if(k == "motion_pixel_mm") ok = toDouble(v, c.motionPixelMm);
            else if(k == "motion_mean_mm") ok = v.empty() ? (c.motionMeanMm = -1, true) : toDouble(v, c.motionMeanMm);
            else if(k == "motion_changed_frac") ok = v.empty() ? (c.motionChangedFrac = -1, true) : toDouble(v, c.motionChangedFrac);
            else if(k == "min_free_gb") ok = toDouble(v, c.minFreeGb);
            else if(k == "min_free_tmpfs_mb") ok = toDouble(v, c.minFreeTmpfsMb);
            else if(k == "recordings_dir") c.recordingsDir = v;
            else if(k == "writer_threads") ok = toInt(v, c.writerThreads);
            else if(k == "user") c.user = v;
            else if(k == "tap_stamp") c.tapStamp = v;
            else { err = where + "unknown key '" + k + "'"; return false; }
            if(!ok) { err = where + (err.empty() ? "bad value for " + k + ": '" + v + "'" : err); return false; }
        }
    }
    const DepthMode *m = findDepthMode(c.depthMode);
    if(!m) { err = "depth_mode is nfov_unbinned, nfov_binned, wfov_binned or wfov_unbinned (got '" + c.depthMode + "')"; return false; }
    if(!modeAllowsFps(*m, c.depthFps)) { err = "depth_fps " + std::to_string(c.depthFps) + " is not offered in " + c.depthMode + " (" + modeFpsList(*m) + ")"; return false; }
    if(c.colorFps != 5 && c.colorFps != 15 && c.colorFps != 25 && c.colorFps != 30) { err = "color_fps is 5, 15, 25 or 30"; return false; }
    if(!(c.ringS == -1 || (c.ringS > 0 && c.ringS <= 30))) { err = "ring_s is auto or in (0, 30]"; return false; }
    if(c.softFilter != "keep" && c.softFilter != "on" && c.softFilter != "off") { err = "soft_filter is keep, on or off"; return false; }
    if(c.pngLevel < 0 || c.pngLevel > 9) { err = "png_level is 0-9"; return false; }
    if(!(c.motionLagS > 0 && c.motionLagS <= c.ringSEff())) { err = "motion_lag_s is in (0, ring_s]"; return false; }
    if(!(c.motionPixelMm > 0)) { err = "motion_pixel_mm is > 0"; return false; }
    if(c.writerThreads < 1 || c.writerThreads > 16) { err = "writer_threads is 1-16"; return false; }
    if(c.recordingsDir.empty() || c.recordingsDir[0] != '/') { err = "recordings_dir is an absolute path"; return false; }
    if(c.tapStamp != "envelope" && c.tapStamp != "global" && c.tapStamp != "host") { err = "tap_stamp is envelope, global or host"; return false; }
    if(!(c.minFreeGb >= 0)) { err = "min_free_gb is >= 0"; return false; }
    if(!(c.minFreeTmpfsMb >= 0)) { err = "min_free_tmpfs_mb is >= 0"; return false; }
    return true;
}

std::string configJson(const Config &c) {
    std::ostringstream o;
    o << "{\"depth_mode\":\"" << c.depthMode << "\",\"depth_fps\":" << c.depthFps << ",\"color_fps\":" << c.colorFps << ",\"color\":\"" << c.colorW << "x"
      << c.colorH << "\",\"ring_s\":" << fmtD(c.ringSEff()) << ",\"ring_s_auto\":" << (c.ringS < 0 ? "true" : "false") << ",\"ring_capacity\":" << c.ringCap() << ",\"soft_filter\":\"" << c.softFilter << "\",\"png_level\":" << c.pngLevel
      << ",\"min_free_gb\":" << fmtD(c.minFreeGb) << ",\"min_free_tmpfs_mb\":" << fmtD(c.minFreeTmpfsMb) << ",\"labels\":\"" << jsonEsc(c.labelsText) << "\",\"motion_lag_s\":" << fmtD(c.motionLagS)
      << ",\"motion_pixel_mm\":" << fmtD(c.motionPixelMm) << ",\"motion_mean_mm\":" << (c.motionMeanMm < 0 ? "null" : fmtD(c.motionMeanMm))
      << ",\"motion_changed_frac\":" << (c.motionChangedFrac < 0 ? "null" : fmtD(c.motionChangedFrac)) << ",\"recordings_dir\":\""
      << jsonEsc(c.recordingsDir) << "\",\"writer_threads\":" << c.writerThreads << ",\"sync_roles\":\"" << jsonEsc(c.syncRoles)
      << "\",\"depth_delay_us\":\"" << jsonEsc(c.depthDelays) << "\",\"tap_stamp\":\"" << c.tapStamp << "\",\"user\":\"" << jsonEsc(c.user)
      << "\",\"source\":\"" << jsonEsc(c.source) << "\"}";
    return o.str();
}

// ---- frame slots ------------------------------------------------------------------------------------------------------
// A pool of preallocated frame buffers with reference counts. Every call is made with the owning camera's mutex held;
// a holder of a reference may read the bytes without it (a slot's buffer is only resized while nobody holds it).
// A slot's bytes, left uninitialised (no zero fill): the kernel backs a page only when a frame first reaches it, so the
// resident memory follows the frames (a 100 KB JPEG in a 256 KB colour slot costs 100 KB), not the slots' capacity.
struct Buf {
    std::unique_ptr<uint8_t[]> p;
    size_t                     n = 0;
    uint8_t                   *data() { return p.get(); }
    const uint8_t             *data() const { return p.get(); }
    size_t                     size() const { return n; }
    void                       resize(size_t want) { p.reset(new uint8_t[want]); n = want; }  // contents not kept
};
struct Slot {
    Buf    buf;
    size_t len  = 0;
    int    refs = 0;
};
class Pool {
public:
    void init(size_t n, size_t bytes) {
        slots_.clear();
        slots_.resize(n);
        free_.clear();
        free_.reserve(n);
        for(size_t i = 0; i < n; ++i) {
            slots_[i].buf.resize(bytes);
            free_.push_back(int(n - 1 - i));
        }
    }
    int acquire(size_t need) {
        if(free_.empty()) return -1;
        int i = free_.back();
        free_.pop_back();
        Slot &s = slots_[size_t(i)];
        if(s.buf.size() < need) s.buf.resize(need + need / 4);  // the only allocation: a frame larger than this slot held before
        s.refs = 1;
        s.len  = 0;
        return i;
    }
    void ref(int i) {
        if(i >= 0) slots_[size_t(i)].refs++;
    }
    void unref(int i) {
        if(i < 0) return;
        if(--slots_[size_t(i)].refs == 0) free_.push_back(i);
    }
    Slot       &at(int i) { return slots_[size_t(i)]; }
    size_t      size() const { return slots_.size(); }
    size_t      capacityBytes() const {
        size_t b = 0;
        for(auto &s: slots_) b += s.buf.size();
        return b;
    }
    size_t      freeCount() const { return free_.size(); }

private:
    std::vector<Slot> slots_;
    std::vector<int>  free_;
};

// What the SDK said about a frame, and when the host got it.
struct Meta {
    uint64_t sdkIndex = 0, devUs = 0, sysUs = 0, glbUs = 0;
    int64_t  mono = 0, real = 0;
    uint32_t bytes = 0;
};

struct ColorEnt {
    int      slot = -1;
    Meta     m;
    uint64_t n         = 0;  // the camera's colour frame number (the tap's seq is its low 32 bits)
    int64_t  captureNs = 0;
    uint16_t flags     = 0;
    int      w = 0, h = 0;
};
struct IrEnt {
    int  slot = -1;
    Meta m;
    int  w = 0, h = 0;
};
// One depth frame in the ring, with the colour (and IR) frame paired to it by device timestamp, and its motion scores.
struct DepthEnt {
    int      slot = -1;
    Meta     m;
    uint64_t seq = 0;  // the camera's depth frame number since it started streaming (consecutive: the ring holds every stored frame)
    int      w = 0, h = 0;
    int      color = -1, cw = 0, ch = 0;
    Meta     cm;
    bool     colorPending = false;
    int      ir = -1, iw = 0, ih = 0;
    Meta     im;
    bool     irPending = false;
    double   meanMm = -1, changedFrac = -1;  // against the frame motion_lag_s earlier; -1: no score (counts as moving)
    bool     moving = true;
};

// The two motion scores of docs/femtod-protocol.md section 5 between two depth frames, over every 4th pixel each way
// from (0, 0), counting pixels valid (non-zero) in both. False (no score: counts as moving) when fewer than 16 pixels, or
// under 1 % of the grid, are valid in both: too few to say anything (stricter than robot/femto/motion_check.py, which
// scores any n >= 1; the golden does not reach the difference). Scores in double: a float's 0.05 is above 0.05.
// The Femto Bolt's depth unit is 1 mm (calibration.json depth_value_scale_mm); the scores are in those units.
bool motionScore(const uint16_t *a, const uint16_t *b, int w, int h, double pixelMm, double &meanMm, double &changedFrac,
                 uint64_t *kept = nullptr) {
    uint64_t n = 0, sum = 0, changed = 0, grid = 0;
    for(int y = 0; y < h; y += 4) {
        const uint16_t *ra = a + size_t(y) * size_t(w), *rb = b + size_t(y) * size_t(w);
        for(int x = 0; x < w; x += 4) {
            ++grid;
            unsigned va = ra[x], vb = rb[x];
            if(!va || !vb) continue;
            unsigned d = va > vb ? va - vb : vb - va;
            changed += double(d) > pixelMm;
            sum += d > 200 ? 200 : d;
            ++n;
        }
    }
    if(kept) *kept = n;
    if(n < 16 || n * 100 < grid) return false;
    meanMm      = double(sum) / double(n);
    changedFrac = double(changed) / double(n);
    return true;
}

// A depth frame's capture time for the motion check's lag (device clock, us; the host's receipt when the device gives
// none). Frames of one camera only: the device clocks of two cameras are not comparable.
inline int64_t motionUs(const Meta &m) { return m.devUs ? int64_t(m.devUs) : m.mono / 1000; }

// Frame i's lag partner (protocol section 5, motion_check.py partner()): the newest earlier frame j with
// t[j] <= t[i] - lag + half a frame period, and only if t[j] >= t[i] - lag - half a period; else -1 (a gap in the stream,
// or the stream's first lag). ts(k) gives frame k's time in us for k >= lo; scans at most `maxBack` frames back.
template <class Ts>
int64_t lagPartner(int64_t i, int64_t lo, Ts ts, double fps, double lagS, int64_t maxBack) {
    int64_t half = int64_t(std::llround(0.5e6 / fps)), target = ts(i) - int64_t(std::llround(lagS * 1e6));
    for(int64_t k = i - 1; k >= lo && k >= i - maxBack; --k) {
        int64_t t = ts(k);
        if(t <= target + half) return t >= target - half ? k : -1;
    }
    return -1;
}

// The pre-request run rule (protocol section 5, motion_check.py still_run_start()) over frames lo..end: the frames
// (newest first, every `stride`-th from `end`, at most maxPicks) of the longest run ending at `end` in which no frame
// moves, shortened from its old end until its first and last picks also score under the thresholds. moves(k): frame k
// moves (or has no score); inRun(k): frame k may be in the run at all (pre_max_s); stillPair(a, b): frames a and b
// score under the thresholds. Empty: not even the newest frame qualifies.
template <class Moves, class InRun, class StillPair>
void stillRun(int64_t lo, int64_t end, int stride, int maxPicks, Moves moves, InRun inRun, StillPair stillPair, std::vector<int64_t> &picks) {
    picks.clear();
    int64_t first = end + 1;
    while(first - 1 >= lo && inRun(first - 1) && !moves(first - 1)) --first;
    for(int64_t k = end; k >= first && int(picks.size()) < maxPicks; k -= stride) picks.push_back(k);
    while(picks.size() >= 2 && !stillPair(picks.back(), picks.front())) picks.pop_back();
}

// Frames per second over the last two seconds of arrivals.
struct Rate {
    int64_t t[64] = {};
    int     n = 0, head = 0;
    void    add(int64_t ns) {
        t[head] = ns;
        head    = (head + 1) % 64;
        if(n < 64) n++;
    }
    double fps(int64_t now) const {
        int     cnt = 0;
        int64_t oldest = 0, newest = 0;
        for(int i = 0; i < n; ++i) {
            int64_t v = t[(head - 1 - i + 64) % 64];
            if(now - v > 2000000000LL) break;
            if(cnt == 0) newest = v;
            oldest = v;
            cnt++;
        }
        if(cnt < 2 || newest <= oldest) return 0;
        return double(cnt - 1) * 1e9 / double(newest - oldest);
    }
};

struct StreamCounters {
    uint64_t frames = 0, indexGaps = 0, missed = 0, poolDrops = 0;
    int64_t  lastIndex = -1, lastMono = 0;
    Rate     rate;
    uint64_t costNs = 0, costN = 0;  // the frame path's thread CPU, for status cost_us
    void     arrive(uint64_t sdkIndex, int64_t mono) {
        frames++;
        int64_t fi = int64_t(sdkIndex);
        if(lastIndex >= 0 && fi != lastIndex + 1) {
            indexGaps++;
            if(fi > lastIndex) missed += uint64_t(fi - lastIndex - 1);
        }
        lastIndex = fi;
        lastMono  = mono;
        rate.add(mono);
    }
};

// Maps the camera's device clock (us) onto CLOCK_MONOTONIC, for the tap's capture_ns (docs/femtod-protocol.md section 3).
//
// What the clocks are (measured on the 2026-12-15 recordings, robot/femto 20261215T231055Z-scene-still): the SDK's
// system_ts_us is the host's CLOCK_REALTIME when the frame reached the SDK (the colour callback runs 0.07-1.8 ms after
// it, median 0.08 ms; depth 160-630 ms after it, behind the depth engine); device_ts_us is the camera's own clock, the
// same clock for colour and depth (their global-minus-device offsets agree within 2 ms), running 30 ppm off the host's.
// So each frame gives an upper bound on (receipt - device time): the receipt time minus the device stamp, which is the
// fixed transport latency plus that frame's queueing jitter. The lower envelope of those bounds over a sliding window
// (the minimum over ten 1-second buckets) removes the jitter: capture_ns = device_us * 1000 + that minimum is the
// device stamp on the host's clock, as early as the quickest frame of the last 10 s says the stamps can be. It is
// reset when the device clock jumps (back, or forward by more than 5 s). The fixed part of the latency stays in it: on
// 2026-12-15 at 5 fps colour reached the host about 400 ms after its SDK global stamp (two frame periods), a figure to
// re-measure at 30 fps on the robot (tap_stamp = global uses the SDK's own device-to-host mapping instead).
struct ClockMap {
    static const int kBuckets = 10;
    int64_t          bMin[kBuckets] = {}, bStart[kBuckets] = {};
    int              nb = 0, cur = -1, samples = 0;
    uint64_t         lastDev = 0;
    void             reset() { nb = 0; cur = -1; samples = 0; }
    bool             map(uint64_t devUs, int64_t receiptNs, int64_t &out) {
        if(devUs == 0) return false;
        if(samples && (devUs < lastDev || devUs - lastDev > 5000000ULL)) reset();
        lastDev     = devUs;
        int64_t off = receiptNs - int64_t(devUs) * 1000;
        if(cur < 0 || receiptNs - bStart[cur] >= 1000000000LL) {
            cur         = (cur + 1) % kBuckets;
            bStart[cur] = receiptNs;
            bMin[cur]   = off;
            if(nb < kBuckets) nb++;
        } else if(off < bMin[cur]) {
            bMin[cur] = off;
        }
        samples++;
        int64_t m = bMin[cur];
        for(int i = 0; i < nb; ++i) m = std::min(m, bMin[i]);
        out = int64_t(devUs) * 1000 + m;
        return samples >= 5;  // a few frames before the envelope means anything; until then the host's receipt time
    }
};

// The tap's 32-byte header (docs/femtod-protocol.md section 3), little-endian.
void tapHeader(uint8_t *o, uint16_t flags, uint16_t w, uint16_t h, uint32_t seq, uint64_t captureNs, uint32_t len) {
    auto put16 = [&](int at, uint16_t v) { o[at] = uint8_t(v); o[at + 1] = uint8_t(v >> 8); };
    auto put32 = [&](int at, uint32_t v) { for(int i = 0; i < 4; ++i) o[at + i] = uint8_t(v >> (8 * i)); };
    memcpy(o, "FTP1", 4);
    put16(4, 32);
    put16(6, flags);
    put16(8, w);
    put16(10, h);
    put32(12, seq);
    for(int i = 0; i < 8; ++i) o[16 + i] = uint8_t(captureNs >> (8 * i));
    put32(24, len);
    memcpy(o + 28, "MJPG", 4);
}

// ---- the depth tap's message (docs/femtod-protocol.md section 9) ----------------------------------------------------
struct DepthHeader {
    uint32_t seq = 0, unitUm = 0;
    uint16_t dw = 0, dh = 0, cw = 0, ch = 0;
    int64_t  depthNs = 0, colorNs = 0, receivedNs = 0, askedNs = 0, sentNs = 0;
    uint32_t depthLen = 0, colorLen = 0;
};
const size_t kDepthHeader = 80;
void depthHeader(uint8_t *o, const DepthHeader &h) {
    auto put = [&o](uint64_t v, int bytes) { for(int i = 0; i < bytes; ++i) *o++ = uint8_t(v >> (8 * i)); };
    auto tag = [&o](const char *t) { memcpy(o, t, 4); o += 4; };
    tag("FDP1");
    put(kDepthHeader, 2);
    put(0, 2);
    put(h.seq, 4);
    put(h.unitUm, 4);
    for(uint16_t v: {h.dw, h.dh, h.cw, h.ch}) put(v, 2);
    for(int64_t v: {h.depthNs, h.colorNs, h.receivedNs, h.askedNs, h.sentNs}) put(uint64_t(v), 8);
    put(h.depthLen, 4);
    put(h.colorLen, 4);
    tag("RVL1");
    tag(h.colorLen ? "MJPG" : "\0\0\0");
}

// The most bytes rvlPack writes for n pixels: a difference has 17 bits, so 6 nibbles; the counts of zeros and non-zeros take
// less than the pixels they save, but for a long run's (at most 7 nibbles each) and the last word's filling.
size_t rvlMax(size_t n) { return n * 3 + 16; }
// RVL1: n depth counts packed without loss into out (rvlMax(n) bytes); returns the bytes written.
size_t rvlPack(const uint16_t *px, size_t n, uint8_t *out) {
    uint8_t *o    = out;
    uint32_t word = 0;
    int      left = 8;  // nibbles still free in word
    auto put = [&](uint32_t v) {
        do {
            uint32_t nib = v & 7;
            v >>= 3;
            word = word << 4 | (v ? nib | 8 : nib);
            if(--left == 0) {
                memcpy(o, &word, 4);  // little-endian, as every machine this runs on
                o += 4;
                left = 8;
            }
        } while(v);
    };
    const uint16_t *end = px + n;
    int             prev = 0;
    while(px < end) {
        const uint16_t *from = px;
        while(px < end && !*px) ++px;
        put(uint32_t(px - from));
        from = px;
        while(px < end && *px) ++px;
        put(uint32_t(px - from));
        for(; from < px; ++from) {
            int d = int(*from) - prev;
            prev  = *from;
            put(d >= 0 ? uint32_t(d) * 2 : uint32_t(-d) * 2 - 1);
        }
    }
    if(left < 8) {
        word <<= 4 * left;
        memcpy(o, &word, 4);
        o += 4;
    }
    return size_t(o - out);
}

// Width and height from a JPEG's SOF marker; false when there is none.
bool jpegSize(const uint8_t *p, size_t n, int &w, int &h) {
    if(n < 4 || p[0] != 0xFF || p[1] != 0xD8) return false;
    size_t i = 2;
    while(i + 9 < n) {
        if(p[i] != 0xFF) { ++i; continue; }
        uint8_t mk = p[i + 1];
        if(mk == 0xFF) { ++i; continue; }
        if(mk == 0xD8 || mk == 0x01 || (mk >= 0xD0 && mk <= 0xD7)) { i += 2; continue; }
        size_t len = size_t(p[i + 2]) << 8 | p[i + 3];
        if(mk >= 0xC0 && mk <= 0xCF && mk != 0xC4 && mk != 0xC8 && mk != 0xCC) {
            h = int(p[i + 5]) << 8 | p[i + 6];
            w = int(p[i + 7]) << 8 | p[i + 8];
            return w > 0 && h > 0;
        }
        i += 2 + len;
    }
    return false;
}

enum CamState { kOpening = 0, kBusy = 1, kMissing = 2, kStreaming = 3 };
const char *stateName(int s) { return s == kStreaming ? "streaming" : s == kBusy ? "busy" : s == kMissing ? "missing" : "opening"; }

struct TapClient {
    int      fd   = -1;
    int      slot = -1;  // the colour slot in flight, or -1
    uint8_t  hdr[32];
    size_t   off = 0, total = 0;
    int64_t  lastProgress = 0;
    uint64_t sent = 0, dropped = 0, lastSeen = 0;
    bool     haveSeen = false, dead = false;
};

// A reader of the depth tap: it asks for each picture, and gets one message at a time.
struct DepthClient {
    int      fd = -1;
    uint8_t  in[8];  // the request being read
    size_t   inLen   = 0;
    bool     asked   = false;  // a request waits for its picture
    uint64_t nearNs  = 0;
    int64_t  askedNs = 0;
    uint64_t next    = 0;  // the first depth frame number it has not got or passed over yet
    // The message in flight (total > 0): the header, the packed depth and the colour's slot.
    uint8_t  hdr[kDepthHeader];
    Buf      packed;
    size_t   packedLen = 0, off = 0, total = 0;
    int      color = -1;
    int64_t  lastProgress = 0;
    bool     dead = false;
};
const size_t kMaxDepthClients = 4;

// When a picture was taken, on CLOCK_MONOTONIC, by the recordings' rule (protocol section 9); 0 without a global stamp.
int64_t takenNs(const Meta &m) {
    int64_t t = m.glbUs ? int64_t(m.glbUs) * 1000 - (m.real - m.mono) : 0;
    return t > 0 ? t : 0;
}

// One camera of the service: its state, its frame ring and colour history, its taps.
struct Camera {
    std::string label, serial, usbPort = "", kind = "femto-bolt";
    std::atomic<int> state{kOpening};
    std::string      reason = "not opened yet";  // why it is not streaming (under m)
    const Config    *cfg    = nullptr;

    std::mutex              m;
    std::condition_variable cv;  // a depth frame was stored or a pairing resolved (jobs wait on it)
    Pool                    depthPool, colorPool, irPool;
    std::vector<DepthEnt>   ring;  // ring[seq % ring.size()] for depthSeq - ringCount <= seq < depthSeq
    uint64_t                depthSeq = 0;
    size_t                  ringCount = 0;
    std::vector<ColorEnt>   chist;  // chist[n % chist.size()] for colorN - chCount <= n < colorN
    uint64_t                colorN = 0;
    size_t                  chCount = 0;
    std::vector<IrEnt>      ihist;
    uint64_t                irN = 0;
    size_t                  ihCount = 0;
    int                     pending = 0;  // ring entries waiting for their colour or IR
    StreamCounters          sd, sc, si;
    ClockMap                clk;
    int                     lagN = 2;            // frames between a depth frame and the one its motion is scored against
    int                     colorFpsEff = 0;     // what colour actually runs at (depth_fps when the SDK refuses different rates)
    std::string             rateNote;
    std::string             calibration;         // calibration.json as read when the camera was opened
    std::string             profDepth, profColor, profIr, syncRole = "keep", restoreNote = "nothing changed", temperature = "null";
    float                   depthScale = 1.f;
    uint64_t                depthScaleChanges = 0;
    std::atomic<bool>       irWanted{false}, irOn{false};
    std::atomic<bool>       tapNew{false};
    std::atomic<bool>       depthAsked{false};  // a depth client waits: a new depth picture wakes the IO thread
    uint64_t                depthUnstamped = 0;
    int64_t                 streamingSince = 0;

    // IO thread only
    int                    tapListen = -1;
    std::vector<TapClient> taps;
    uint64_t               tapSentGone = 0, tapDroppedGone = 0;
    uint64_t               tapCostNs = 0, tapCostN = 0;
    int                      depthListen = -1;
    std::vector<DepthClient> depthTaps;
    uint64_t                 depthTapSent = 0, depthTapCostNs = 0, depthTapCostN = 0;

    size_t ringN() const { return ring.size(); }
    DepthEnt *entry(uint64_t seq) {  // under m
        if(seq >= depthSeq || seq + ringCount < depthSeq) return nullptr;
        return &ring[size_t(seq % ring.size())];
    }

    // Sizes every pool, once, at the first open (the rates come from the config, which does not change while the service
    // runs). A reopen keeps them: a job may still hold slots of the last stream, and frame numbers carry on.
    bool allocated = false;
    // A new stream: drops what the ring holds, starts a new clock map, and sizes the pools if this is the first.
    void allocate(int depthW, int depthH, int colorFps) {
        std::lock_guard<std::mutex> lk(m);
        clearLocked();
        colorFpsEff = colorFps;
        clk.reset();
        sizeLocked(depthW, depthH);
    }
    // Sizes the pools if nothing has yet (before a pipeline starts, so no frame arrives to an empty ring). Keeps frames.
    void ensureSized(int depthW, int depthH) {
        std::lock_guard<std::mutex> lk(m);
        sizeLocked(depthW, depthH);
    }
    void sizeLocked(int depthW, int depthH) {
        if(allocated) return;
        allocated    = true;
        dW = depthW; dH = depthH;
        int    dfps  = cfg->depthFps;
        size_t rn    = cfg->ringCap();
        size_t hist  = size_t(std::max(cfg->colorFps, dfps)) + 4;  // a second of colour, to pair depth frames with
        ring.assign(rn, DepthEnt());
        chist.assign(hist, ColorEnt());
        depthPool.init(rn + slack() + 1, size_t(depthW) * size_t(depthH) * 2);  // + 1 being packed for the depth tap
        colorPool.init(rn + slack() + hist + 8 + kMaxDepthClients + 4, 256 * 1024);  // + 8 taps and the depth taps in flight; 1280x720 MJPEG measured 36-104 KB
        lagN = std::max(1, int(std::lround(cfg->motionLagS * dfps)));
    }
    int    dW = 0, dH = 0;
    size_t slack() const { return size_t(std::max(32, 4 * cfg->depthFps)); }  // frames a job holds after the ring let go (the writers' backlog)
    // IR's pool is made the first time a job asks for IR (most never do). Before the IR stream starts.
    void prepareIr() {
        std::lock_guard<std::mutex> lk(m);
        if(irPool.size()) return;
        ihist.assign(size_t(std::max(8, cfg->depthFps + 4)), IrEnt());
        irPool.init(ihist.size() + slack(), size_t(dW) * size_t(dH) * 2);
    }
    // Drops every frame the ring and histories hold (a job's own references keep theirs alive).
    void clearLocked() {
        for(size_t i = 0; i < ringCount && !ring.empty(); ++i) {
            DepthEnt &e = ring[size_t((depthSeq - 1 - i) % ring.size())];
            depthPool.unref(e.slot);
            colorPool.unref(e.color);
            irPool.unref(e.ir);
            e = DepthEnt();
        }
        ringCount = 0;
        for(size_t i = 0; i < chCount && !chist.empty(); ++i) {
            ColorEnt &e = chist[size_t((colorN - 1 - i) % chist.size())];
            colorPool.unref(e.slot);
            e = ColorEnt();
        }
        chCount = 0;
        for(size_t i = 0; i < ihCount && !ihist.empty(); ++i) {
            IrEnt &e = ihist[size_t((irN - 1 - i) % ihist.size())];
            irPool.unref(e.slot);
            e = IrEnt();
        }
        ihCount = 0;
        pending = 0;
    }

    uint64_t devOf(const Meta &mt) const { return mt.devUs ? mt.devUs : uint64_t(mt.mono / 1000); }

    // The colour frame nearest a depth frame by device time; resolved when a colour frame at or after it exists (no
    // later one can be nearer) or when forced. Under m.
    void pairColor(DepthEnt &e, bool force) {
        if(chCount == 0) {
            if(force) e.colorPending = false;
            return;
        }
        uint64_t t = devOf(e.m);
        const ColorEnt *best = nullptr;
        uint64_t bestD = UINT64_MAX;
        bool     after = false;
        for(size_t i = 0; i < chCount; ++i) {
            const ColorEnt &c = chist[size_t((colorN - 1 - i) % chist.size())];
            uint64_t ct = devOf(c.m);
            if(ct >= t) after = true;
            uint64_t d = ct > t ? ct - t : t - ct;
            if(d < bestD) { bestD = d; best = &c; }
        }
        if(!after && !force) { e.colorPending = true; return; }
        e.colorPending = false;
        int fps = colorFpsEff > 0 ? colorFpsEff : cfg->colorFps;
        uint64_t tol = uint64_t(500000 / fps) + 10000;  // half a colour period and 10 ms (free-run: the sensors are not locked)
        if(best && bestD <= tol) {
            e.color = best->slot;
            colorPool.ref(e.color);
            e.cm = best->m; e.cw = best->w; e.ch = best->h;
        }
    }
    void pairIr(DepthEnt &e, bool force) {
        uint64_t t = devOf(e.m);
        for(size_t i = 0; i < ihCount; ++i) {
            const IrEnt &r = ihist[size_t((irN - 1 - i) % ihist.size())];
            uint64_t rt = devOf(r.m), d = rt > t ? rt - t : t - rt;
            if(d <= uint64_t(250000 / cfg->depthFps)) {  // the same exposure: IR and depth carry the same stamp
                e.ir = r.slot; irPool.ref(e.ir); e.im = r.m; e.iw = r.w; e.ih = r.h; e.irPending = false;
                return;
            }
        }
        e.irPending = !force;
    }
    // Resolves ring entries still waiting for a pairing: when a frame they wait for arrived, or after a second.
    void resolvePending(int64_t now, bool force) {
        if(!pending) return;
        int left = 0;
        for(size_t i = 0; i < ringCount; ++i) {
            DepthEnt &e = ring[size_t((depthSeq - 1 - i) % ring.size())];
            if(!e.colorPending && !e.irPending) continue;
            bool f = force || now - e.m.mono > 1000000000LL;
            if(e.colorPending) pairColor(e, f);
            if(e.irPending) pairIr(e, f);
            left += (e.colorPending || e.irPending);
        }
        if(left != pending) cv.notify_all();
        pending = left;
    }

    // The picture that answers a depth client's request (protocol section 9), or null while there is none. Under m.
    const DepthEnt *depthFor(const DepthClient &t) {
        const DepthEnt *best = nullptr;
        uint64_t bestD = UINT64_MAX, nearNs = t.nearNs;
        bool     sure  = false;  // no nearer one can come
        for(size_t i = 0; i < ringCount; ++i) {
            const DepthEnt &e = ring[size_t((depthSeq - 1 - i) % ring.size())];
            if(e.seq < t.next) break;
            uint64_t at = uint64_t(takenNs(e.m));
            size_t   px = size_t(e.w) * size_t(e.h);
            if(!at || depthPool.at(e.slot).len < px * 2 || px > size_t(dW) * size_t(dH)) continue;
            if(!nearNs) {
                if(!e.colorPending) return &e;
                continue;
            }
            uint64_t d = at > nearNs ? at - nearNs : nearNs - at;
            sure = sure || at >= nearNs || d <= uint64_t(500000000 / cfg->depthFps);
            if(d < bestD) { bestD = d; best = &e; }
        }
        return sure && !best->colorPending ? best : nullptr;
    }

    // ---- the frame path (the source's thread) -------------------------------------------------------------------
    void pushDepth(const Meta &mt, const uint8_t *data, size_t n, int w, int h) {
        CountAllocs ca;
        int64_t c0 = threadCpuNs();
        int slot;
        {
            std::lock_guard<std::mutex> lk(m);
            slot = depthPool.acquire(n);
            if(slot < 0) { sd.poolDrops++; sd.arrive(mt.sdkIndex, mt.mono); return; }
        }
        Slot &s = depthPool.at(slot);  // ours alone until linked
        memcpy(s.buf.data(), data, n);
        s.len = n;
        {
            std::lock_guard<std::mutex> lk(m);
            sd.arrive(mt.sdkIndex, mt.mono);
            depthUnstamped += !takenNs(mt);
            size_t idx = size_t(depthSeq % ring.size());
            if(ringCount == ring.size()) {
                DepthEnt &old = ring[idx];
                if(old.colorPending || old.irPending) pending--;
                depthPool.unref(old.slot);
                colorPool.unref(old.color);
                irPool.unref(old.ir);
            } else {
                ringCount++;
            }
            DepthEnt &e = ring[idx];
            e = DepthEnt();
            e.slot = slot; e.m = mt; e.seq = depthSeq; e.w = w; e.h = h;
            depthSeq++;
            pairColor(e, false);
            if(irOn) pairIr(e, false);
            if(e.colorPending || e.irPending) pending++;
            // The partner by capture time, not by count: a dropped frame must not shorten the lag.
            int64_t pj = lagPartner(int64_t(e.seq), int64_t(depthSeq - ringCount),
                                    [&](int64_t k) { return motionUs(ring[size_t(uint64_t(k) % ring.size())].m); }, cfg->depthFps,
                                    cfg->motionLagS, 4 * int64_t(lagN) + 4);
            if(DepthEnt *ref = pj >= 0 ? entry(uint64_t(pj)) : nullptr) {
                if(ref->w == w && ref->h == h && n >= size_t(w) * size_t(h) * 2)
                    e.moving = !motionScore(reinterpret_cast<const uint16_t *>(s.buf.data()),
                                            reinterpret_cast<const uint16_t *>(depthPool.at(ref->slot).buf.data()), w, h, cfg->motionPixelMm,
                                            e.meanMm, e.changedFrac) ||
                               overThreshold(e.meanMm, e.changedFrac);
            }
            resolvePending(mt.mono, false);
            if(state != kStreaming) {
                state          = kStreaming;
                reason         = "";
                streamingSince = mt.mono;
            }
            sd.costNs += uint64_t(threadCpuNs() - c0);
            sd.costN++;
        }
        cv.notify_all();
        if(depthAsked) wakeIo();
    }
    bool overThreshold(double meanMm, double changedFrac) const {
        // Without both thresholds measured, every frame counts as moving: no pre-request frames (protocol section 6).
        if(cfg->motionMeanMm < 0 || cfg->motionChangedFrac < 0) return true;
        return meanMm > cfg->motionMeanMm || changedFrac > cfg->motionChangedFrac;
    }

    void pushColor(const Meta &mt, const uint8_t *data, size_t n, int w, int h) {
        CountAllocs ca;
        int64_t c0 = threadCpuNs();
        int slot;
        {
            std::lock_guard<std::mutex> lk(m);
            slot = colorPool.acquire(n);
            if(slot < 0) { sc.poolDrops++; sc.arrive(mt.sdkIndex, mt.mono); return; }
        }
        Slot &s = colorPool.at(slot);
        memcpy(s.buf.data(), data, n);
        s.len = n;
        // capture_ns (protocol section 3, ClockMap above): receipt on CLOCK_MONOTONIC is the SDK's system stamp
        // (CLOCK_REALTIME) moved by the realtime-monotonic offset at the callback, or the callback itself without one.
        int64_t  receipt = mt.sysUs ? int64_t(mt.sysUs) * 1000 - (mt.real - mt.mono) : mt.mono;
        int64_t  cap     = mt.mono;
        uint16_t flags   = 1;
        {
            std::lock_guard<std::mutex> lk(m);
            sc.arrive(mt.sdkIndex, mt.mono);
            int64_t mapped = 0;
            bool    warm   = clk.map(mt.devUs, receipt, mapped);
            if(cfg->tapStamp == "envelope" && warm) { cap = mapped; flags = 3; }
            else if(cfg->tapStamp == "global" && mt.glbUs) { cap = int64_t(mt.glbUs) * 1000 - (mt.real - mt.mono); flags = 3; }
            else if(cfg->tapStamp != "host") cap = receipt;
            size_t idx = size_t(colorN % chist.size());
            if(chCount == chist.size()) colorPool.unref(chist[idx].slot);
            else chCount++;
            ColorEnt &e = chist[idx];
            e.slot = slot; e.m = mt; e.n = colorN; e.captureNs = cap; e.flags = flags; e.w = w; e.h = h;
            colorN++;
            resolvePending(mt.mono, false);
            sc.costNs += uint64_t(threadCpuNs() - c0);
            sc.costN++;
        }
        tapNew = true;
        wakeIo();
    }

    void pushIr(const Meta &mt, const uint8_t *data, size_t n, int w, int h) {
        CountAllocs ca;
        int slot;
        {
            std::lock_guard<std::mutex> lk(m);
            slot = irPool.acquire(n);
            if(slot < 0) { si.poolDrops++; si.arrive(mt.sdkIndex, mt.mono); return; }
        }
        if(ihist.empty()) {  // IR before prepareIr(): cannot happen, IR starts only after it
            std::lock_guard<std::mutex> lk(m);
            irPool.unref(slot);
            return;
        }
        Slot &s = irPool.at(slot);
        memcpy(s.buf.data(), data, n);
        s.len = n;
        {
            std::lock_guard<std::mutex> lk(m);
            si.arrive(mt.sdkIndex, mt.mono);
            size_t idx = size_t(irN % ihist.size());
            if(ihCount == ihist.size()) irPool.unref(ihist[idx].slot);
            else ihCount++;
            IrEnt &e = ihist[idx];
            e.slot = slot; e.m = mt; e.w = w; e.h = h;
            irN++;
            resolvePending(mt.mono, false);
        }
        cv.notify_all();
    }

    void setState(int st, const std::string &why) {
        std::lock_guard<std::mutex> lk(m);
        if(st != kStreaming) {
            clearLocked();
            cv.notify_all();
        }
        state  = st;
        reason = why;
    }
};

// ---- jobs: still and record (docs/femtod-protocol.md sections 2 and 4) -------------------------------------------
std::string errJson(const std::string &code, const std::string &msg) {
    return "{\"ok\":false,\"error\":\"" + code + "\",\"message\":\"" + jsonEsc(msg) + "\"}";
}

// Lines for control clients, from the job thread to the IO thread.
std::mutex                                       g_outM;
std::vector<std::pair<uint64_t, std::string>>    g_out;
void postLine(uint64_t client, const std::string &line) {
    {
        std::lock_guard<std::mutex> lk(g_outM);
        g_out.emplace_back(client, line);
    }
    wakeIo();
}

struct JobSpec {
    std::string kind, label, line, parent;
    int         frames = 0, stride = 1, outFps = 0, k = 1, irEvery = 0;
    double      preMaxS = 0, maxWaitS = -1, seconds = 0;
    bool        tmpfs = false;  // parent on a tmpfs: min_free_tmpfs_mb is its floor, not min_free_gb (onTmpfs)
};

struct JobState {
    JobSpec               spec;
    int64_t               requestMono = 0;
    std::atomic<bool>     stopReq{false};
    std::vector<uint64_t> clients;  // who gets the final line (under g_jobM)
    std::atomic<int>      written{0};
    std::string           root;  // the job's folder, made before the accepted line names it
};

std::mutex                g_jobM;
std::shared_ptr<JobState> g_job;
std::thread               g_jobThread;
std::string               g_lastJob = "null";  // {kind,label,ok,dir,error} without finished_s_ago
int64_t                   g_lastJobMono = 0;

// A frame a job took: its own references to the depth slot and the colour/IR paired with it.
struct Pick {
    DepthEnt e;
    bool     pre = false;
};

void refPick(Camera &c, const DepthEnt &e) {  // under c.m
    c.depthPool.ref(e.slot);
    c.colorPool.ref(e.color);
    c.irPool.ref(e.ir);
}
void unrefPick(Camera &c, const DepthEnt &e) {
    std::lock_guard<std::mutex> lk(c.m);
    c.depthPool.unref(e.slot);
    c.colorPool.unref(e.color);
    c.irPool.unref(e.ir);
}

bool scorePair(Camera &c, const DepthEnt &a, const DepthEnt &b, double &mean, double &changed) {
    if(a.w != b.w || a.h != b.h || a.slot < 0 || b.slot < 0) return false;
    return motionScore(reinterpret_cast<const uint16_t *>(c.depthPool.at(a.slot).buf.data()),
                       reinterpret_cast<const uint16_t *>(c.depthPool.at(b.slot).buf.data()), a.w, a.h, c.cfg->motionPixelMm, mean, changed);
}

// The pre-request frames of a still (protocol section 2 `pre_max_s`, section 5): the newest unbroken run of still frames
// that ends at the request and lies within pre_max_s of it, taken on the stride grid from its newest frame, then
// shortened from its old end until its first and last frames also score under the thresholds. Under c.m. Chronological.
void selectPre(Camera &c, const JobSpec &j, int64_t T, std::vector<Pick> &out) {
    out.clear();
    const Config &cf = *c.cfg;
    if(j.preMaxS <= 0 || j.irEvery > 0 || cf.motionMeanMm < 0 || cf.motionChangedFrac < 0 || c.ringCount == 0) return;
    DepthEnt *newest = c.entry(c.depthSeq - 1);
    if(!newest || T - newest->m.mono > int64_t(1.5e9 / cf.depthFps) + 100000000LL) return;  // the run must end at the request
    std::vector<int64_t> picks;
    auto at = [&](int64_t k) -> DepthEnt & { return *c.entry(uint64_t(k)); };
    stillRun(int64_t(c.depthSeq - c.ringCount), int64_t(c.depthSeq - 1), j.stride, j.frames, [&](int64_t k) { return at(k).moving; },
             [&](int64_t k) { return T - at(k).m.mono <= int64_t(j.preMaxS * 1e9); },
             [&](int64_t a, int64_t b) {
                 double mean = -1, changed = -1;
                 return scorePair(c, at(a), at(b), mean, changed) && !c.overThreshold(mean, changed);
             },
             picks);
    for(auto it = picks.rbegin(); it != picks.rend(); ++it) {
        Pick p;
        p.e   = at(*it);
        p.pre = true;
        if(p.e.colorPending) p.e.color = -1;  // filled once paired (finalize)
        if(p.e.irPending) p.e.ir = -1;
        refPick(c, p.e);
        out.push_back(p);
    }
}

// One still decision per frameset (protocol section 5): a moment moves when EITHER camera moves there, so every camera's
// pre-request frames lie inside the window that all of them hold still in. Each camera's run (selectPre) ends at the
// request; this cuts every run to the latest-starting one (host receipt times, the one clock the cameras share, within
// half a frame period), to the same number of frames (the newest), and checks each camera's first-vs-last pair again
// on what is left, shortening all of them together until every camera passes. Returns the frames per camera.
int jointPre(const std::vector<Camera *> &cams, std::vector<std::vector<Pick>> &pre, const JobSpec &, int preN, int depthFps) {
    auto trimTo = [&](size_t i, int n) {
        while(int(pre[i].size()) > n) {
            unrefPick(*cams[i], pre[i].front().e);  // the oldest
            pre[i].erase(pre[i].begin());
        }
    };
    int64_t tol = int64_t(0.5e9 / std::max(1, depthFps));
    for(;;) {
        for(size_t i = 0; i < cams.size(); ++i) trimTo(i, preN);
        if(preN <= 0) return 0;
        int64_t start = INT64_MIN;  // the latest first frame of any camera
        for(auto &p: pre) start = std::max(start, p.front().e.m.mono);
        int n = preN;
        for(auto &p: pre) {
            int keep = 0;
            for(auto &k: p) keep += k.e.m.mono >= start - tol;
            n = std::min(n, keep);
        }
        if(n < preN) { preN = n; continue; }
        bool ok = true;
        for(size_t i = 0; i < cams.size() && ok; ++i) {
            if(pre[i].size() < 2) continue;
            std::lock_guard<std::mutex> lk(cams[i]->m);
            double mean = -1, changed = -1;
            ok = scorePair(*cams[i], pre[i].front().e, pre[i].back().e, mean, changed) && !cams[i]->overThreshold(mean, changed);
        }
        if(ok) return preN;
        preN--;
    }
}

// One camera's part of a job.
struct CamJob {
    Camera           *cam = nullptr;
    std::vector<Pick> pre;
    uint64_t          nextSeq = 0;
    bool              complete = false;
    std::string       dir;
    std::ofstream     idxD, idxC, idxI;
    int               n = 0, preUsed = 0, colorWritten = 0, colorUnmatched = 0, irWritten = 0, irSkipped = 0, irUnmatched = 0;
    int64_t           firstMono = 0, lastMono = 0, lastTakeMono = 0;
    uint64_t          firstDev = 0, lastDev = 0, firstCDev = 0, lastCDev = 0, firstIDev = 0, lastIDev = 0;
    int64_t           firstCMono = 0, lastCMono = 0, firstIMono = 0, lastIMono = 0;
    int64_t           lastSdk = -1, lastCSdk = -1;
    uint64_t          indexGaps = 0, missed = 0, cIndexGaps = 0;
    double            maxMean = -1, maxChanged = -1;
    bool              anyUnscored = false;
    DepthEnt          first;  // held (an extra depth reference) for the first-vs-last score
    bool              haveFirst = false;
    DepthEnt          last;
    std::ostringstream frames;  // still.json's per-frame list
};

std::string utcStamp() {
    time_t t = time(nullptr);
    tm     g{};
    gmtime_r(&t, &g);
    char b[32];
    strftime(b, sizeof b, "%Y%m%dT%H%M%SZ", &g);
    return b;
}

// Gives every file and folder under root to the configured user (the index CSVs, and anything a failed job kept).
int chownOne(const char *p, const struct stat *, int, struct FTW *) {
    if(lchown(p, g_ownUid, g_ownGid) != 0) {}
    return 0;
}
void chownTree(const std::string &root) {
    if(geteuid() != 0 || g_ownUid == uid_t(-1)) return;
    nftw(root.c_str(), chownOne, 16, FTW_PHYS);
}
int removeOne(const char *p, const struct stat *, int flag, struct FTW *) {
    if(flag == FTW_DP) rmdir(p);
    else unlink(p);
    return 0;
}
void removeTree(const std::string &root) { nftw(root.c_str(), removeOne, 16, FTW_DEPTH | FTW_PHYS); }

class JobRunner {
public:
    JobRunner(std::vector<Camera *> cams, const Config &cfg, std::shared_ptr<JobState> st, std::vector<std::vector<Pick>> pre)
        : cams_(cams), cfg_(cfg), st_(st), w_(1u << 20, cfg.writerThreads) {
        for(size_t i = 0; i < cams.size(); ++i) {
            cj_.emplace_back(new CamJob);
            cj_.back()->cam = cams[i];
            cj_.back()->pre = std::move(pre[i]);
        }
    }
    ~JobRunner() {
        w_.finish();
        for(auto &c: cj_) {
            for(auto &p: c->pre) unrefPick(*c->cam, p.e);
            if(c->haveFirst) {
                std::lock_guard<std::mutex> lk(c->cam->m);
                c->cam->depthPool.unref(c->first.slot);
            }
        }
    }
    void run();
    void setNext(const std::vector<uint64_t> &next) {
        for(size_t i = 0; i < cj_.size(); ++i) cj_[i]->nextSeq = next[i];
    }

private:
    bool        fail(const std::string &code, const std::string &msg, bool keep);
    bool        finalize(CamJob &c, Pick &p);
    void        writeFrame(CamJob &c, Pick &p);
    std::string summaryJson(double seconds, const std::string &stoppedEarly);
    std::string stillJson(double captureS, double writeS);
    void        finish(bool ok, const std::string &line, const std::string &code);

    std::vector<Camera *>                cams_;
    const Config                        &cfg_;
    std::shared_ptr<JobState>            st_;
    Writer                               w_;
    std::vector<std::unique_ptr<CamJob>> cj_;
    std::string                          root_;
    std::atomic<int>                     writeFailures_{0};
    std::vector<std::pair<Camera *, int>> irTurnedOn_;
};

void JobRunner::finish(bool ok, const std::string &line, const std::string &code) {
    std::vector<uint64_t> to;
    {
        std::lock_guard<std::mutex> lk(g_jobM);
        to = st_->clients;
        std::ostringstream o;
        o << "{\"kind\":\"" << st_->spec.kind << "\",\"label\":\"" << jsonEsc(st_->spec.label) << "\",\"ok\":" << (ok ? "true" : "false")
          << ",\"dir\":" << (root_.empty() ? std::string("null") : "\"" + jsonEsc(root_) + "\"") << ",\"error\":"
          << (code.empty() ? std::string("null") : "\"" + code + "\"");
        g_lastJob     = o.str();
        g_lastJobMono = monoNs();
        g_job.reset();
    }
    std::cout << "[job] " << st_->spec.kind << " " << st_->spec.label << ": " << line << std::endl;
    for(uint64_t id: to) postLine(id, line);
}

bool JobRunner::fail(const std::string &code, const std::string &msg, bool keep) {
    w_.finish();
    if(!root_.empty()) {
        if(!keep) { removeTree(root_); root_.clear(); }  // a failed still leaves nothing behind
        else chownTree(root_);
    }
    std::string line = "{\"ok\":false,\"event\":\"failed\",\"job\":\"" + st_->spec.kind + "\",\"error\":\"" + code + "\",\"message\":\"" + jsonEsc(msg) +
                       "\",\"dir\":" + (root_.empty() ? std::string("null") : "\"" + jsonEsc(root_) + "\"") + "}";
    finish(false, line, code);
    return false;
}

// Fills a pre-request frame's colour (or IR) when it was still waiting for it at the request. False: wait and retry.
bool JobRunner::finalize(CamJob &c, Pick &p) {
    if(!p.e.colorPending && !p.e.irPending) return true;
    Camera &cam = *c.cam;
    std::lock_guard<std::mutex> lk(cam.m);
    DepthEnt *e = cam.entry(p.e.seq);
    if(e && (e->colorPending || e->irPending) && monoNs() - e->m.mono > 1000000000LL) {
        if(e->colorPending) cam.pairColor(*e, true);
        if(e->irPending) cam.pairIr(*e, true);
    }
    if(e && (e->colorPending || e->irPending)) return false;
    if(p.e.colorPending) {
        p.e.colorPending = false;
        if(e && e->color >= 0) { p.e.color = e->color; p.e.cm = e->cm; p.e.cw = e->cw; p.e.ch = e->ch; cam.colorPool.ref(p.e.color); }
    }
    if(p.e.irPending) {
        p.e.irPending = false;
        if(e && e->ir >= 0) { p.e.ir = e->ir; p.e.im = e->im; p.e.iw = e->iw; p.e.ih = e->ih; cam.irPool.ref(p.e.ir); }
    }
    return true;
}

// Queues one frame's files (straight from its slots) and writes its index rows. The writer hands each slot back.
void JobRunner::writeFrame(CamJob &c, Pick &p) {
    Camera   &cam = *c.cam;
    DepthEnt &e   = p.e;
    int       n   = c.n++;
    char      fn[64];
    auto      row = [&](std::ofstream &o, const Meta &m, const std::string &file, const char *note) {
        o << n << ',' << m.sdkIndex << ',' << m.devUs << ',' << m.sysUs << ',' << m.glbUs << ',' << m.mono << ',' << m.real << ',' << m.bytes << ',' << file
          << ',' << note << '\n';
    };
    if(!c.haveFirst) {
        std::lock_guard<std::mutex> lk(cam.m);
        cam.depthPool.ref(e.slot);
        c.first     = e;
        c.haveFirst = true;
        c.firstMono = e.m.mono;
        c.firstDev  = e.m.devUs;
    }
    c.last     = e;
    c.lastMono = e.m.mono;
    c.lastDev  = e.m.devUs;
    if(c.lastSdk >= 0) {
        int64_t d = int64_t(e.m.sdkIndex) - c.lastSdk, want = st_->spec.kind == "still" ? st_->spec.stride : st_->spec.k;
        if(!p.pre && d != want) { c.indexGaps++; if(d > want) c.missed += uint64_t(d - want); }
    }
    c.lastSdk = int64_t(e.m.sdkIndex);
    if(e.meanMm < 0) c.anyUnscored = true;
    c.maxMean    = std::max(c.maxMean, e.meanMm);
    c.maxChanged = std::max(c.maxChanged, e.changedFrac);
    c.frames << (n ? "," : "") << "\n      {\"n\":" << n << ",\"pre\":" << (p.pre ? "true" : "false") << ",\"seq\":" << e.seq << ",\"host_mono_ns\":" << e.m.mono
             << ",\"mean_mm\":" << (e.meanMm < 0 ? "null" : fmtD(e.meanMm, 5)) << ",\"changed_frac\":" << (e.changedFrac < 0 ? "null" : fmtD(e.changedFrac, 5))
             << ",\"color\":" << (e.color >= 0 ? "true" : "false") << "}";
    c.preUsed += p.pre;

    Camera *cp = &cam;
    auto    st = st_;
    std::atomic<int> *wf = &writeFailures_;
    // depth
    {
        Slot &s   = cam.depthPool.at(e.slot);
        bool  png = s.len >= size_t(e.w) * size_t(e.h) * 2;
        snprintf(fn, sizeof fn, png ? "depth/%06d.png" : "depth/%06d.raw", n);
        Job j;
        j.path  = c.dir + "/" + fn;
        j.png16 = png;
        j.w = e.w; j.h = e.h;
        j.src = s.buf.data(); j.srcN = s.len; j.level = cfg_.pngLevel;
        int slot = e.slot;
        j.done = [cp, slot, wf](bool ok) {
            if(!ok) (*wf)++;
            std::lock_guard<std::mutex> lk(cp->m);
            cp->depthPool.unref(slot);
        };
        w_.push(std::move(j));
        row(c.idxD, e.m, fn, "");
        e.slot = -1;  // the writer owns that reference now
    }
    // colour
    if(e.color >= 0) {
        Slot &s = cam.colorPool.at(e.color);
        snprintf(fn, sizeof fn, "color/%06d.jpg", n);
        Job j;
        j.path = c.dir + "/" + fn;
        j.src = s.buf.data(); j.srcN = s.len;
        int slot = e.color;
        j.done = [cp, slot, wf](bool ok) {
            if(!ok) (*wf)++;
            std::lock_guard<std::mutex> lk(cp->m);
            cp->colorPool.unref(slot);
        };
        w_.push(std::move(j));
        row(c.idxC, e.cm, fn, "");
        if(!c.colorWritten) { c.firstCDev = e.cm.devUs; c.firstCMono = e.cm.mono; }
        c.lastCDev = e.cm.devUs; c.lastCMono = e.cm.mono;
        if(c.lastCSdk >= 0 && int64_t(e.cm.sdkIndex) <= c.lastCSdk) c.cIndexGaps++;
        c.lastCSdk = int64_t(e.cm.sdkIndex);
        c.colorWritten++;
        e.color = -1;
    } else {
        Meta none;
        row(c.idxC, none, "", "no-colour-match");
        c.colorUnmatched++;
    }
    // IR
    int ie = st_->spec.irEvery;
    if(ie > 0) {
        if(e.ir >= 0 && n % ie == 0) {
            Slot &s   = cam.irPool.at(e.ir);
            bool  png = s.len >= size_t(e.iw) * size_t(e.ih) * 2;
            snprintf(fn, sizeof fn, png ? "ir/%06d.png" : "ir/%06d.raw", n);
            Job j;
            j.path  = c.dir + "/" + fn;
            j.png16 = png;
            j.w = e.iw; j.h = e.ih;
            j.src = s.buf.data(); j.srcN = s.len; j.level = cfg_.pngLevel;
            int slot = e.ir;
            j.done = [cp, slot, wf](bool ok) {
                if(!ok) (*wf)++;
                std::lock_guard<std::mutex> lk(cp->m);
                cp->irPool.unref(slot);
            };
            w_.push(std::move(j));
            row(c.idxI, e.im, fn, "");
            if(!c.irWritten) { c.firstIDev = e.im.devUs; c.firstIMono = e.im.mono; }
            c.lastIDev = e.im.devUs; c.lastIMono = e.im.mono;
            c.irWritten++;
            e.ir = -1;
        } else if(e.ir >= 0) {
            row(c.idxI, e.im, "", "ir-every");
            c.irSkipped++;
        } else {
            Meta none;
            row(c.idxI, none, "", "no-ir-match");
            c.irUnmatched++;
        }
    }
    unrefPick(cam, e);  // whatever was not handed to the writer (an IR frame skipped by ir_every)
    e = DepthEnt();
    st_->written++;
}

std::string JobRunner::summaryJson(double seconds, const std::string &stoppedEarly) {
    const JobSpec &j   = st_->spec;
    int            k   = j.kind == "still" ? j.stride : j.k;
    double         out = double(cfg_.depthFps) / k;
    std::ostringstream o;
    o.precision(9);
    o << "{\"seconds\":" << seconds << ",\"stopped_early\":" << (stoppedEarly.empty() ? std::string("null") : "\"" + jsonEsc(stoppedEarly) + "\"")
      << ",\"min_free_gb\":" << cfg_.minFreeGb << ",\"fps\":" << out << ",\"depth_mode\":\"" << cfg_.depthMode << "\",\"ir_every\":" << j.irEvery
      << ",\"warmup_s\":0,\"soft_filter\":\"" << cfg_.softFilter << "\",\"post_filters\":\"\",\"sync_roles\":\"" << jsonEsc(cfg_.syncRoles)
      << "\",\"writer_failures\":" << writeFailures_ << ",\"writer_max_queue\":" << w_.maxDepth() << ",\"source\":\"femtod\",\"depth_fps\":" << cfg_.depthFps
      << ",\"out_fps\":" << out << ",\"job\":\"" << j.kind << "\",\"cameras\":{";
    bool firstCam = true;
    for(auto &cp: cj_) {
        CamJob &c   = *cp;
        Camera &cam = *c.cam;
        std::lock_guard<std::mutex> lk(cam.m);
        auto stream = [&](const char *name, int delivered, int written, int skipped, uint64_t gaps, uint64_t missed, uint64_t fd, uint64_t ld, int64_t fm,
                          int64_t lm, int unmatched) {
            o << "\"" << name << "\":{\"delivered\":" << delivered << ",\"written\":" << written << ",\"skipped\":" << skipped << ",\"queue_drops\":0"
              << ",\"index_gaps\":" << gaps << ",\"missed_frames\":" << missed << ",\"first_device_ts_us\":" << fd << ",\"last_device_ts_us\":" << ld
              << ",\"first_host_mono_ns\":" << fm << ",\"last_host_mono_ns\":" << lm << ",\"unmatched\":" << unmatched << "}";
        };
        o << (firstCam ? "" : ",") << "\n \"" << cam.label << "\":{\"serial\":\"" << jsonEsc(cam.serial) << "\",\"kind\":\"" << cam.kind << "\",\"framesets\":" << c.n
          << ",\"warmup_framesets\":0,\"sync_role\":\"" << cam.syncRole << "\",\"settings_restored\":\"" << jsonEsc(cam.restoreNote)
          << "\",\"temperature_first\":" << cam.temperature << ",\"temperature_last\":" << cam.temperature
          << ",\"post_filter_errors\":0,\"post_filter_no_output\":0,\"depth_value_scale_mm\":" << cam.depthScale
          << ",\"depth_value_scale_changes\":" << cam.depthScaleChanges << ",\"ir_every\":" << j.irEvery << ",\"pre_frames\":" << c.preUsed
          << ",\"color_fps\":" << cam.colorFpsEff << ",\"profiles\":{\"depth\":\"" << jsonEsc(cam.profDepth) << "\",\"color\":\"" << jsonEsc(cam.profColor)
          << "\",\"ir\":\"" << (j.irEvery > 0 ? jsonEsc(cam.profIr) : std::string("off")) << "\"},\"streams\":{";
        stream("color", c.colorWritten, c.colorWritten, 0, c.cIndexGaps, 0, c.firstCDev, c.lastCDev, c.firstCMono, c.lastCMono, c.colorUnmatched);
        o << ",";
        stream("depth", c.n, c.n, 0, c.indexGaps, c.missed, c.firstDev, c.lastDev, c.firstMono, c.lastMono, 0);
        if(j.irEvery > 0) {
            o << ",";
            stream("ir", c.irWritten + c.irSkipped, c.irWritten, c.irSkipped, 0, 0, c.firstIDev, c.lastIDev, c.firstIMono, c.lastIMono, c.irUnmatched);
        }
        o << "}}";
        firstCam = false;
    }
    o << "}}\n";
    return o.str();
}

std::string JobRunner::stillJson(double captureS, double writeS) {
    const JobSpec &j = st_->spec;
    std::ostringstream o;
    o << "{\n  \"request\":\"" << jsonEsc(j.line) << "\",\n  \"job\":\"" << j.kind << "\",\n  \"label\":\"" << jsonEsc(j.label) << "\",\n  \"frames\":" << j.frames
      << ",\n  \"stride\":" << j.stride << ",\n  \"pre_max_s\":" << fmtD(j.preMaxS) << ",\n  \"max_wait_s\":" << fmtD(j.maxWaitS) << ",\n  \"depth_fps\":"
      << cfg_.depthFps << ",\n  \"motion\":{\"lag_s\":" << fmtD(cfg_.motionLagS) << ",\"pixel_mm\":" << fmtD(cfg_.motionPixelMm) << ",\"mean_mm\":"
      << (cfg_.motionMeanMm < 0 ? "null" : fmtD(cfg_.motionMeanMm)) << ",\"changed_frac\":" << (cfg_.motionChangedFrac < 0 ? "null" : fmtD(cfg_.motionChangedFrac))
      << "},\n  \"request_mono_ns\":" << st_->requestMono << ",\n  \"capture_s\":" << fmtD(captureS) << ",\n  \"write_s\":" << fmtD(writeS) << ",\n  \"cameras\":{";
    bool firstCam = true;
    for(auto &cp: cj_) {
        CamJob &c = *cp;
        double  mean = -1, changed = -1;
        bool    scored = false;
        if(c.haveFirst && c.n >= 2) {
            std::lock_guard<std::mutex> lk(c.cam->m);
            // c.last's slot went to the writer; the camera's ring may still hold it, else no first-vs-last score
            DepthEnt *le = c.cam->entry(c.last.seq);
            if(le) scored = scorePair(*c.cam, c.first, *le, mean, changed);
        }
        o << (firstCam ? "" : ",") << "\n    \"" << c.cam->label << "\":{\"pre_frames\":" << c.preUsed << ",\"post_frames\":" << (c.n - c.preUsed)
          << ",\"first_last\":{\"mean_mm\":" << (scored ? fmtD(mean, 5) : "null") << ",\"changed_frac\":" << (scored ? fmtD(changed, 5) : "null")
          << "},\"frames\":[" << c.frames.str() << "\n    ]}";
        firstCam = false;
    }
    o << "\n  }\n}\n";
    return o.str();
}

void JobRunner::run() {
    const JobSpec &j  = st_->spec;
    const int64_t  T  = st_->requestMono;
    const bool     still = j.kind == "still";
    const int      k  = still ? j.stride : j.k;
    // The folder <parent>/<UTC>-<label>/ exists already (startJob made it, so the accepted line could name it); the
    // cameras' folders go in it: <camera>/{depth,color,ir}/.
    root_ = st_->root;
    for(auto &cp: cj_) {
        CamJob &c = *cp;
        c.dir     = root_ + "/" + c.cam->label;
        mkdirs(c.dir + "/depth");
        mkdirs(c.dir + "/color");
        if(j.irEvery > 0) mkdirs(c.dir + "/ir");
        for(const char *sub: {"", "/depth", "/color", "/ir"})
            if(*sub != '/' || sub[1] != 'i' || j.irEvery > 0) ownPath(c.dir + sub);
        const char *hdr = "seq,sdk_index,device_ts_us,system_ts_us,global_ts_us,host_mono_ns,host_realtime_ns,bytes,file,note\n";
        c.idxD.open(c.dir + "/index_depth.csv");
        c.idxC.open(c.dir + "/index_color.csv");
        c.idxD << hdr;
        c.idxC << hdr;
        if(j.irEvery > 0) { c.idxI.open(c.dir + "/index_ir.csv"); c.idxI << hdr; }
        if(!c.idxD || !c.idxC || (j.irEvery > 0 && !c.idxI)) return (void)fail("write_failed", "cannot write in " + c.dir, false);
    }
    // IR (protocol section 2 `ir_every`): switched on for this job, and the post-request frames start once it flows.
    if(j.irEvery > 0) {
        for(auto &cp: cj_) {
            cp->cam->prepareIr();
            cp->cam->irWanted = true;
        }
        int64_t until = monoNs() + 5000000000LL;
        for(auto &cp: cj_) {
            Camera &cam = *cp->cam;
            std::unique_lock<std::mutex> lk(cam.m);
            while(!(cam.irOn && cam.ihCount > 0) && monoNs() < until && !g_stop) cam.cv.wait_for(lk, std::chrono::milliseconds(50));
            if(!(cam.irOn && cam.ihCount > 0)) {
                lk.unlock();
                for(auto &c2: cj_) c2->cam->irWanted = false;
                return (void)fail("no_camera", "[" + cam.label + "] no IR within 5 s of asking for it", false);
            }
            cp->nextSeq = cam.depthSeq;
        }
    }
    struct IrOff {
        std::vector<std::unique_ptr<CamJob>> &cj;
        bool on;
        ~IrOff() { if(on) for(auto &c: cj) c->cam->irWanted = false; }
    } irOff{cj_, j.irEvery > 0};
    // calibration.json: the one read when the camera was opened (with IR on, the one read when IR started, which adds the
    // IR profile's intrinsics).
    for(auto &cp: cj_) {
        std::string calib;
        {
            std::lock_guard<std::mutex> lk(cp->cam->m);
            calib = cp->cam->calibration;
        }
        if(!writeFileAtomic(cp->dir + "/calibration.json", calib))
            return (void)fail("write_failed", "cannot write " + cp->dir + "/calibration.json", false);
    }

    // Pre-request frames first: they are written while the rest arrive.
    for(auto &cp: cj_) {
        CamJob &c = *cp;
        for(auto &p: c.pre) {
            int64_t until = monoNs() + 2000000000LL;
            while(!finalize(c, p)) {
                if(monoNs() > until) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            p.e.colorPending = p.e.irPending = false;
            writeFrame(c, p);
        }
        c.pre.clear();
    }
    int64_t endNs    = j.seconds > 0 ? T + int64_t(j.seconds * 1e9) : INT64_MAX;
    int64_t deadline = still ? T + int64_t(j.maxWaitS * 1e9) : (j.seconds > 0 ? endNs + 3000000000LL : INT64_MAX);
    int64_t nextDisk = 0;
    std::string stoppedEarly;
    std::vector<Pick> got;
    int64_t lastTake = T;
    for(;;) {
        bool allDone = true;
        for(auto &cp: cj_) {
            CamJob &c = *cp;
            if(still && c.n >= j.frames) c.complete = true;
            if(c.complete) continue;
            got.clear();
            {
                Camera &cam = *c.cam;
                std::lock_guard<std::mutex> lk(cam.m);
                if(cam.state != kStreaming)
                    return (void)fail("no_camera", "[" + cam.label + "] stopped streaming: " + cam.reason, !still);
                while(c.nextSeq < cam.depthSeq) {
                    DepthEnt *e = cam.entry(c.nextSeq);
                    if(!e) return (void)fail("internal", "[" + cam.label + "] frame " + std::to_string(c.nextSeq) + " left the ring before the job took it", !still);
                    if(!still && e->m.mono >= endNs) { c.complete = true; break; }
                    if(e->colorPending || e->irPending) {
                        if(monoNs() - e->m.mono <= 1000000000LL) break;  // its colour may still come
                        if(e->colorPending) cam.pairColor(*e, true);
                        if(e->irPending) cam.pairIr(*e, true);
                    }
                    Pick p;
                    p.e = *e;
                    refPick(cam, p.e);
                    got.push_back(p);
                    c.nextSeq += uint64_t(k);
                    if(still && c.n + int(got.size()) >= j.frames) break;
                }
            }
            for(auto &p: got) {
                writeFrame(c, p);
                lastTake = monoNs();
            }
            if(still && c.n >= j.frames) c.complete = true;
            if(!c.complete) allDone = false;
        }
        if(allDone) break;
        if(st_->stopReq) {
            // A record stops when asked (stop, or the service stopping) and keeps what it wrote. A still is never asked
            // (`stop` refuses one): only SIGTERM gets here, and a half-taken still is no still (protocol section 2).
            if(still) return (void)fail("stopped", "the service is stopping: the still was not finished", false);
            stoppedEarly = "stop";
            break;
        }
        int64_t now = monoNs();
        if(now > nextDisk) {
            double free = freeGb(j.parent);
            double floorGb = j.tmpfs ? cfg_.minFreeTmpfsMb / 1000 : cfg_.minFreeGb;
            if(free >= 0 && free < floorGb) {
                std::ostringstream why;
                if(j.tmpfs) why << "free space " << fmtD(free * 1000, 5) << " MB (tmpfs) below min_free_tmpfs_mb " << fmtD(cfg_.minFreeTmpfsMb) << " MB";
                else why << "free space " << fmtD(free, 3) << " GB below min_free_gb " << fmtD(cfg_.minFreeGb) << " GB";
                w_.finish();
                writeFileAtomic(root_ + "/summary.json", summaryJson((now - T) / 1e9, why.str()));
                return (void)fail("disk_full", why.str(), true);
            }
            nextDisk = now + 500000000LL;
        }
        if(now > deadline) {
            if(still) return (void)fail("timeout", "post-request frames did not arrive within max_wait_s " + fmtD(j.maxWaitS), false);
            break;
        }
        Camera &c0 = *cj_.front()->cam;
        std::unique_lock<std::mutex> lk(c0.m);
        c0.cv.wait_for(lk, std::chrono::milliseconds(20));
    }
    int64_t captureEnd = monoNs();
    double  captureS   = cj_.empty() ? 0 : std::max(0.0, (lastTake - T) / 1e9);
    bool allPre = true;
    for(auto &cp: cj_) allPre = allPre && cp->preUsed == cp->n;
    if(allPre) captureS = 0;
    w_.finish();
    double writeS = (monoNs() - captureEnd) / 1e9;
    for(auto &cp: cj_) {
        cp->idxD.close();
        cp->idxC.close();
        if(cp->idxI.is_open()) cp->idxI.close();
    }
    double seconds = still ? (cj_.front()->n > 1 ? (cj_.front()->lastMono - cj_.front()->firstMono) / 1e9 : 0) + double(k) / cfg_.depthFps
                           : (j.seconds > 0 && stoppedEarly.empty() ? j.seconds : (monoNs() - T) / 1e9);
    // The index CSVs are closed (final) above; summary.json and still.json appear whole, the last files before the done
    // line (docs/femtod-protocol.md section 4).
    if(!writeFileAtomic(root_ + "/summary.json", summaryJson(seconds, stoppedEarly))) writeFailures_++;
    if(still && !writeFileAtomic(root_ + "/still.json", stillJson(captureS, writeS))) writeFailures_++;
    if(writeFailures_) return (void)fail("write_failed", std::to_string(writeFailures_.load()) + " file(s) could not be written", true);
    chownTree(root_);
    std::ostringstream o;
    o << "{\"ok\":true,\"event\":\"done\",\"job\":\"" << j.kind << "\",\"dir\":\"" << jsonEsc(root_) << "\",\"cameras\":{";
    bool firstCam = true;
    for(auto &cp: cj_) {
        CamJob &c = *cp;
        o << (firstCam ? "" : ",") << "\"" << c.cam->label << "\":{\"frames\":" << c.n << ",\"pre_frames\":" << c.preUsed << ",\"first_mono_ns\":" << c.firstMono
          << ",\"last_mono_ns\":" << c.lastMono << ",\"motion_max\":{\"mean_mm\":" << (c.maxMean < 0 ? "null" : fmtD(c.maxMean, 5)) << ",\"changed_frac\":"
          << (c.maxChanged < 0 ? "null" : fmtD(c.maxChanged, 5)) << ",\"unscored\":" << (c.anyUnscored ? "true" : "false") << "}}";
        firstCam = false;
    }
    o << "},\"request_mono_ns\":" << T << ",\"capture_s\":" << fmtD(captureS, 4) << ",\"write_s\":" << fmtD(writeS, 4);
    if(!still) o << ",\"stopped\":" << (stoppedEarly.empty() ? "false" : "true");
    o << "}";
    finish(true, o.str(), "");
}

// ---- the server: control socket, taps, status (the IO thread) -----------------------------------------------------
// A control connection (protocol section 1). Bounded: at most kMaxCtlClients at once; a client's requests are read
// only while less than kCtlOutHigh of replies waits for it (one that sends without reading stalls itself, not the
// service); one that neither sends, reads nor waits for a job's final line is closed after kCtlIdleNs.
const size_t  kMaxCtlClients = 64;
const size_t  kCtlOutHigh    = 256 * 1024;
const int64_t kCtlIdleNs     = 60 * 1000000000LL;
struct CtlClient {
    int         fd = -1;
    uint64_t    id = 0;
    std::string in, out;
    bool        closing = false;
    bool        eof     = false;  // the client shut its side (shutdown(SHUT_WR), nc -N): its job's final line still goes to it
    int         pending = 0;      // final lines it is owed (a job it started, a record it asked to stop)
    int64_t     lastActive = 0;
};

class Server {
public:
    Server(Config &cfg, std::vector<std::unique_ptr<Camera>> &cams, const std::string &runDir) : cfg_(cfg), cams_(cams), runDir_(runDir) {}
    bool bindAll(std::string &err);
    void loop();
    void deliverFinal(int64_t budgetNs);
    void shutdown();
    std::string replayShift = "null";  // --replay-pace recorded: replay time - recorded time, ns

private:
    int         listenUnix(const std::string &path, std::string &err);
    void        handleLine(CtlClient &c, const std::string &line);
    std::string statusJson();
    void        startJob(CtlClient &c, const std::vector<std::string> &w, const std::string &line);
    void        dispatchTap(Camera &cam);
    void        sendTap(Camera &cam, TapClient &t, int64_t now);
    void        closeTap(Camera &cam, size_t i);
    void        readDepthRequest(DepthClient &t, int64_t now);
    bool        dispatchDepth(Camera &cam);
    void        sendDepth(Camera &cam, DepthClient &t);
    void        closeDepth(Camera &cam, size_t i);

    Config                               &cfg_;
    std::vector<std::unique_ptr<Camera>> &cams_;
    std::string                           runDir_;
    int                                   ctl_ = -1;
    std::vector<CtlClient>                ctls_;
    uint64_t                              nextId_ = 1;
    int64_t                               start_  = monoNs();
    std::vector<std::string>              paths_;
};

int Server::listenUnix(const std::string &path, std::string &err) {
    sockaddr_un a{};
    if(path.size() >= sizeof a.sun_path) { err = path + ": path too long for a Unix socket"; return -1; }
    a.sun_family = AF_UNIX;
    strncpy(a.sun_path, path.c_str(), sizeof a.sun_path - 1);
    unlink(path.c_str());  // a stale socket from a previous run
    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    // SOMAXCONN: when the queue is full, a client whose connect has a timeout (femtoctl) doesn't wait, it fails at once with EAGAIN
    if(fd < 0 || bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof a) != 0 || listen(fd, SOMAXCONN) != 0) {
        err = path + ": " + strerror(errno);
        if(fd >= 0) close(fd);
        return -1;
    }
    chmod(path.c_str(), 0660);
    if(geteuid() == 0 && g_ownGid != gid_t(-1) && chown(path.c_str(), 0, g_ownGid) != 0) std::cerr << "chown " << path << ": " << strerror(errno) << std::endl;
    paths_.push_back(path);
    return fd;
}

bool Server::bindAll(std::string &err) {
    ctl_ = listenUnix(runDir_ + "/control.sock", err);
    if(ctl_ < 0) return false;
    for(auto &c: cams_) {
        c->tapListen = listenUnix(runDir_ + "/tap-" + c->label + ".sock", err);
        if(c->tapListen < 0) return false;
        c->depthListen = listenUnix(runDir_ + "/depth-" + c->label + ".sock", err);
        if(c->depthListen < 0) return false;
    }
    return true;
}

// After loop() ended (SIGTERM) and the job thread was joined: the job's final line (a record's done, a still's failed
// "stopped") to the clients still connected, within budgetNs, so a client waiting on a job is told how it ended
// instead of seeing the connection drop (protocol section 2).
void Server::deliverFinal(int64_t budgetNs) {
    std::vector<std::pair<uint64_t, std::string>> out;
    {
        std::lock_guard<std::mutex> lk(g_outM);
        out.swap(g_out);
    }
    for(auto &o: out)
        for(auto &c: ctls_)
            if(c.id == o.first) c.out += o.second + "\n";
    int64_t end = monoNs() + budgetNs;
    for(;;) {
        std::vector<pollfd> pf;
        std::vector<CtlClient *> who;
        for(auto &c: ctls_)
            if(!c.out.empty() && !c.closing) { pf.push_back(pollfd{c.fd, POLLOUT, 0}); who.push_back(&c); }
        int64_t left = end - monoNs();
        if(pf.empty() || left <= 0) break;
        if(poll(pf.data(), nfds_t(pf.size()), int(std::min<int64_t>(left / 1000000 + 1, 200))) < 0 && errno != EINTR) break;
        for(size_t i = 0; i < pf.size(); ++i) {
            CtlClient &c = *who[i];
            if(pf[i].revents & (POLLERR | POLLHUP | POLLNVAL)) { c.closing = true; continue; }
            if(!(pf[i].revents & POLLOUT)) continue;
            ssize_t n = send(c.fd, c.out.data(), c.out.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
            if(n > 0) c.out.erase(0, size_t(n));
            else if(n < 0 && errno != EAGAIN && errno != EINTR) c.closing = true;
        }
    }
}

void Server::shutdown() {
    for(auto &c: ctls_) close(c.fd);
    ctls_.clear();
    for(auto &cam: cams_) {
        while(!cam->taps.empty()) closeTap(*cam, 0);
        if(cam->tapListen >= 0) close(cam->tapListen);
        while(!cam->depthTaps.empty()) closeDepth(*cam, 0);
        if(cam->depthListen >= 0) close(cam->depthListen);
    }
    if(ctl_ >= 0) close(ctl_);
    for(auto &p: paths_) unlink(p.c_str());
}

std::string Server::statusJson() {
    int64_t now = monoNs();
    std::ostringstream o;
    o << "{\"ok\":true,\"event\":\"status\",\"version\":\"" << kVersion << "\",\"pid\":" << getpid() << ",\"uptime_s\":" << fmtD((now - start_) / 1e9, 8)
      << ",\"config\":" << configJson(cfg_) << ",\"cameras\":[";
    bool first = true;
    for(auto &cp: cams_) {
        Camera &c = *cp;
        uint64_t sent = c.tapSentGone, dropped = c.tapDroppedGone;
        for(auto &t: c.taps) { sent += t.sent; dropped += t.dropped; }
        std::lock_guard<std::mutex> lk(c.m);
        auto stream = [&](const StreamCounters &s) {
            std::ostringstream q;
            q << "{\"fps_measured\":" << fmtD(s.rate.fps(now), 4) << ",\"frames\":" << s.frames << ",\"index_gaps\":" << s.indexGaps << ",\"missed_frames\":" << s.missed
              << ",\"pool_drops\":" << s.poolDrops << ",\"cost_us\":" << (s.costN ? fmtD(s.costNs / 1e3 / double(s.costN), 4) : "null") << "}";
            return q.str();
        };
        double span = 0;
        if(c.ringCount >= 2) span = (c.entry(c.depthSeq - 1)->m.mono - c.entry(c.depthSeq - c.ringCount)->m.mono) / 1e9;
        o << (first ? "" : ",") << "{\"label\":\"" << c.label << "\",\"serial\":\"" << jsonEsc(c.serial) << "\",\"state\":\"" << stateName(c.state)
          << "\",\"reason\":" << (c.reason.empty() ? std::string("null") : "\"" + jsonEsc(c.reason) + "\"") << ",\"usb_port\":\"" << jsonEsc(c.usbPort)
          << "\",\"color_fps_effective\":" << c.colorFpsEff << ",\"rate_note\":" << (c.rateNote.empty() ? std::string("null") : "\"" + jsonEsc(c.rateNote) + "\"")
          << ",\"depth\":" << stream(c.sd) << ",\"color\":" << stream(c.sc);
        if(c.irOn || c.si.frames) o << ",\"ir\":" << stream(c.si);
        // The ring's memory: the bytes of the frames it holds (depth, its paired colour and IR), and what the pools reserve.
        size_t ringBytes = 0;
        for(size_t i = 0; i < c.ringCount; ++i) {
            const DepthEnt &e = *c.entry(c.depthSeq - 1 - i);
            if(e.slot >= 0) ringBytes += c.depthPool.at(e.slot).len;
            if(e.color >= 0) ringBytes += c.colorPool.at(e.color).len;
            if(e.ir >= 0) ringBytes += c.irPool.at(e.ir).len;
        }
        size_t poolBytes = c.depthPool.capacityBytes() + c.colorPool.capacityBytes() + c.irPool.capacityBytes();
        o << ",\"ring_frames\":" << c.ringCount << ",\"ring_capacity\":" << c.ring.size() << ",\"ring_mb\":" << fmtD(ringBytes / 1e6, 4)
          << ",\"pools_mb\":" << fmtD(poolBytes / 1e6, 4) << ",\"ring_span_s\":" << fmtD(span, 4) << ",\"last_depth_age_ms\":"
          << (c.sd.lastMono ? std::to_string((now - c.sd.lastMono) / 1000000) : "null") << ",\"last_color_age_ms\":"
          << (c.sc.lastMono ? std::to_string((now - c.sc.lastMono) / 1000000) : "null") << ",\"motion\":{\"mean_mm\":[";
        // The newest three frames' scores, newest last (null: not scored).
        size_t nm = std::min<size_t>(3, c.ringCount);
        for(size_t i = nm; i-- > 0;) {
            const DepthEnt *e = c.entry(c.depthSeq - 1 - i);
            o << (i + 1 == nm ? "" : ",") << (e->meanMm < 0 ? "null" : fmtD(e->meanMm, 4));
        }
        o << "],\"changed_frac\":[";
        for(size_t i = nm; i-- > 0;) {
            const DepthEnt *e = c.entry(c.depthSeq - 1 - i);
            o << (i + 1 == nm ? "" : ",") << (e->changedFrac < 0 ? "null" : fmtD(e->changedFrac, 4));
        }
        o << "]},\"temperature\":" << c.temperature << ",\"tap_clients\":" << c.taps.size() << ",\"tap_sent\":" << sent << ",\"tap_dropped\":" << dropped
          << ",\"tap_cost_us\":" << (c.tapCostN ? fmtD(c.tapCostNs / 1e3 / double(c.tapCostN), 4) : "null")
          << ",\"depth_tap_clients\":" << c.depthTaps.size() << ",\"depth_tap_sent\":" << c.depthTapSent << ",\"depth_tap_unstamped\":" << c.depthUnstamped
          << ",\"depth_tap_cost_us\":" << (c.depthTapCostN ? fmtD(c.depthTapCostNs / 1e3 / double(c.depthTapCostN), 5) : "null") << ",\"pool_free\":{\"depth\":" << c.depthPool.freeCount()
          << ",\"color\":" << c.colorPool.freeCount() << "}}";
        first = false;
    }
    o << "],\"job\":";
    {
        std::lock_guard<std::mutex> lk(g_jobM);
        if(g_job) {
            double el = (now - g_job->requestMono) / 1e9;
            o << "{\"kind\":\"" << g_job->spec.kind << "\",\"label\":\"" << jsonEsc(g_job->spec.label) << "\",\"elapsed_s\":" << fmtD(el, 4)
              << ",\"frames_written\":" << g_job->written << "}";
        } else {
            o << "null";
        }
        o << ",\"last_job\":";
        if(g_lastJob == "null") o << "null";
        else o << g_lastJob << ",\"finished_s_ago\":" << fmtD((now - g_lastJobMono) / 1e9, 4) << "}";
    }
    double free = freeGb(cfg_.recordingsDir);
    double shm  = freeGb("/dev/shm");
    o << ",\"disk_free_gb\":" << (free < 0 ? std::string("null") : fmtD(free, 4)) << ",\"shm_free_mb\":" << (shm < 0 ? std::string("null") : fmtD(shm * 1000, 5))
      << ",\"frame_path_allocs\":" << g_frameAllocs.load() << ",\"replay_shift_ns\":" << replayShift << "}";
    return o.str();
}

bool safeLabel(const std::string &s) {
    if(s.empty() || s.size() > 64 || s[0] == '.') return false;
    for(char ch: s)
        if(!(isalnum((unsigned char)ch) || ch == '-' || ch == '_' || ch == '.')) return false;
    return true;
}

// A path with every symlink resolved: realpath() of its deepest folder that exists, with the rest (not made yet, so no
// symlink) appended. "" when not even "/" resolves.
std::string resolvedPath(const std::string &p) {
    std::string head = p, tail;
    for(;;) {
        char *r = realpath(head.c_str(), nullptr);
        if(r) {
            std::string out = r;
            free(r);
            if(!tail.empty()) out += (out == "/" ? "" : "/") + tail;
            return out;
        }
        size_t s = head.rfind('/');
        if(s == std::string::npos || head == "/") return "";
        tail = head.substr(s + 1) + (tail.empty() ? "" : "/" + tail);
        head = s == 0 ? "/" : head.substr(0, s);
    }
}

// dir= must be absolute, without "..", control characters or symlinks out, under recordings_dir or /dev/shm: the
// service runs as root. Checked as written and again with symlinks resolved (a link under /dev/shm to elsewhere is
// refused).
bool safeParent(const std::string &d, const Config &cfg) {
    if(d.empty() || d[0] != '/' || d.find("/..") != std::string::npos || d.find("//") != std::string::npos) return false;
    for(char ch: d)
        if(static_cast<unsigned char>(ch) < 0x20 || ch == 0x7f) return false;
    auto under = [](const std::string &path, const std::string &root) {
        std::string r = root;
        while(r.size() > 1 && r.back() == '/') r.pop_back();
        if(r.empty()) return false;
        return path == r || (path.compare(0, r.size(), r) == 0 && (r == "/" || path[r.size()] == '/'));
    };
    if(!under(d, cfg.recordingsDir) && !under(d, "/dev/shm")) return false;
    std::string real = resolvedPath(d);
    if(real.empty()) return false;
    for(const std::string &root: {cfg.recordingsDir, std::string("/dev/shm")}) {
        std::string rr = resolvedPath(root);
        if(under(real, rr.empty() ? root : rr)) return true;
    }
    return false;
}

void Server::startJob(CtlClient &cl, const std::vector<std::string> &w, const std::string &line) {
    auto reply = [&](const std::string &s) { cl.out += s + "\n"; };
    JobSpec j;
    j.kind = w[0];
    j.line = line;
    if(w.size() < 2 || w[1].find('=') != std::string::npos) return reply(errJson("bad_request", j.kind + " needs a label"));
    j.label = w[1];
    if(!safeLabel(j.label)) return reply(errJson("bad_request", "a label is letters, digits, '.', '-' and '_', at most 64"));
    std::map<std::string, std::string> opt;
    for(size_t i = 2; i < w.size(); ++i) {
        auto eq = w[i].find('=');
        if(eq == std::string::npos || eq == 0) return reply(errJson("bad_request", "options are key=value (got '" + w[i] + "')"));
        if(!opt.emplace(w[i].substr(0, eq), w[i].substr(eq + 1)).second) return reply(errJson("bad_request", w[i].substr(0, eq) + " given twice"));
    }
    std::set<std::string> known = j.kind == "still" ? std::set<std::string>{"frames", "stride", "pre_max_s", "max_wait_s", "ir_every", "dir"}
                                                    : std::set<std::string>{"seconds", "out_fps", "ir_every", "dir"};
    for(auto &kv: opt)
        if(!known.count(kv.first)) return reply(errJson("bad_request", "unknown option '" + kv.first + "' for " + j.kind));
    auto geti = [&](const char *k, int &v, int lo, int hi, bool need) -> bool {
        auto it = opt.find(k);
        if(it == opt.end()) return !need;
        return toInt(it->second, v) && v >= lo && v <= hi;
    };
    auto getd = [&](const char *k, double &v, double lo, double hi) -> bool {
        auto it = opt.find(k);
        if(it == opt.end()) return true;
        return toDouble(it->second, v) && v >= lo && v <= hi;
    };
    if(!geti("ir_every", j.irEvery, 0, 1000, false)) return reply(errJson("bad_request", "ir_every is an integer >= 0"));
    j.parent = opt.count("dir") ? opt["dir"] : cfg_.recordingsDir;
    while(j.parent.size() > 1 && j.parent.back() == '/') j.parent.pop_back();
    if(!safeParent(j.parent, cfg_)) return reply(errJson("bad_request", "dir is an absolute path under recordings_dir (" + cfg_.recordingsDir + ") or /dev/shm"));
    if(j.kind == "still") {
        if(!geti("frames", j.frames, 1, 100000, true)) return reply(errJson("bad_request", "still needs frames=<N>, N >= 1"));
        if(!geti("stride", j.stride, 1, 1000, false)) return reply(errJson("bad_request", "stride is an integer >= 1"));
        if(!getd("pre_max_s", j.preMaxS, 0, 3600)) return reply(errJson("bad_request", "pre_max_s is a number >= 0"));
        j.maxWaitS = double(j.frames) * j.stride / cfg_.depthFps + 5;
        if(!getd("max_wait_s", j.maxWaitS, 0, 86400)) return reply(errJson("bad_request", "max_wait_s is a number >= 0"));
    } else {
        if(!opt.count("seconds") || !getd("seconds", j.seconds, 0, 86400)) return reply(errJson("bad_request", "record needs seconds=<S>, S >= 0"));
        if(!geti("out_fps", j.outFps, 1, 1000, true)) return reply(errJson("bad_request", "record needs out_fps=<F>"));
        if(j.outFps > cfg_.depthFps || cfg_.depthFps % j.outFps)
            return reply(errJson("bad_request", "out_fps " + std::to_string(j.outFps) + " does not divide depth_fps " + std::to_string(cfg_.depthFps)));
        j.k = cfg_.depthFps / j.outFps;
    }
    {
        std::lock_guard<std::mutex> lk(g_jobM);
        if(g_job) {
            std::ostringstream m;
            m << "a " << g_job->spec.kind << " job is running (" << g_job->spec.label;
            if(g_job->spec.kind == "record" && g_job->spec.seconds > 0)
                m << ", " << int(std::ceil(g_job->spec.seconds - (monoNs() - g_job->requestMono) / 1e9)) << " s left";
            m << ")";
            return reply(errJson("busy", m.str()));
        }
    }
    for(auto &c: cams_)
        if(c->state != kStreaming) {
            std::string why;
            {
                std::lock_guard<std::mutex> lk(c->m);
                why = c->reason;
            }
            return reply(errJson("no_camera", "[" + c->label + "] is " + stateName(c->state) + (why.empty() ? "" : ": " + why)));
        }
    mkdirs(j.parent);
    double free = freeGb(j.parent);
    if(free < 0) return reply(errJson("write_failed", "cannot use " + j.parent + ": " + strerror(errno)));
    j.tmpfs = onTmpfs(j.parent);
    if(j.tmpfs) {
        // RAM-backed: room for this job by its estimate (an upper bound: raw depth for its PNG, a full colour slot for each
        // JPEG, about 3x what a wfov_binned still writes) and min_free_tmpfs_mb left over (protocol section 6).
        double frames = j.kind == "still" ? double(j.frames) : std::ceil(j.seconds * j.outFps);
        double bytes  = 0;
        for(auto &c: cams_) {
            double d;
            {
                std::lock_guard<std::mutex> lk(c->m);
                d = double(c->dW) * double(c->dH) * 2;
            }
            bytes += frames * (d + 256.0 * 1024 + (j.irEvery > 0 ? d / j.irEvery : 0));
        }
        double estMb = bytes / 1e6, needMb = estMb + cfg_.minFreeTmpfsMb;
        if(free * 1000 < needMb)
            return reply(errJson("disk_full", "free space " + fmtD(free * 1000, 5) + " MB on " + j.parent + " (tmpfs) is below the job's estimate " + fmtD(estMb, 4) +
                                                  " MB plus min_free_tmpfs_mb " + fmtD(cfg_.minFreeTmpfsMb)));
    } else if(free < cfg_.minFreeGb) {
        return reply(errJson("disk_full", "free space " + fmtD(free, 3) + " GB on " + j.parent + " is below min_free_gb " + fmtD(cfg_.minFreeGb)));
    }

    auto st         = std::make_shared<JobState>();
    st->spec        = j;
    st->requestMono = monoNs();
    st->clients.push_back(cl.id);
    std::vector<std::vector<Pick>> pre(cams_.size());
    std::vector<uint64_t>          next(cams_.size());
    int                            preN = INT_MAX;
    std::vector<Camera *>          cams;
    for(size_t i = 0; i < cams_.size(); ++i) {
        Camera &c = *cams_[i];
        cams.push_back(&c);
        std::lock_guard<std::mutex> lk(c.m);
        if(j.kind == "still") selectPre(c, j, st->requestMono, pre[i]);
        next[i] = c.depthSeq;
        preN    = std::min(preN, int(pre[i].size()));
    }
    if(preN == INT_MAX) preN = 0;
    if(j.kind == "still") preN = jointPre(cams, pre, j, preN, cfg_.depthFps);
    for(size_t i = 0; i < cams_.size(); ++i)
        if(!pre[i].empty()) next[i] = pre[i].back().e.seq + uint64_t(j.stride);
    // The job's folder, made here so the accepted line can name it: a client may read the frames as they are written
    // (femtoctl still --tar streams them; docs/femtod-protocol.md section 2).
    std::string base = j.parent + "/" + utcStamp() + "-" + j.label;
    st->root         = base;
    for(int i = 2; mkdir(st->root.c_str(), 0755) != 0; ++i) {
        if(errno != EEXIST || i > 99) {
            std::string why = strerror(errno);
            for(size_t k = 0; k < cams_.size(); ++k) for(auto &p: pre[k]) unrefPick(*cams_[k], p.e);
            return reply(errJson("write_failed", "cannot create " + base + ": " + why));
        }
        st->root = base + "-" + std::to_string(i);
    }
    ownPath(st->root);
    std::ostringstream acc;
    acc << "{\"ok\":true,\"event\":\"accepted\",\"job\":\"" << j.kind << "\",\"label\":\"" << jsonEsc(j.label) << "\",\"dir\":\"" << jsonEsc(st->root) << "\"";
    if(j.kind == "still")
        acc << ",\"frames\":" << j.frames << ",\"stride\":" << j.stride << ",\"pre_frames\":" << preN << ",\"wait_s\":"
            << fmtD(double(j.frames - preN) * j.stride / cfg_.depthFps, 6) << ",\"max_wait_s\":" << fmtD(j.maxWaitS, 6);
    else
        acc << ",\"seconds\":" << fmtD(j.seconds) << ",\"out_fps\":" << j.outFps;
    acc << "}";
    reply(acc.str());
    {
        std::lock_guard<std::mutex> lk(g_jobM);
        g_job = st;
    }
    cl.pending++;
    if(g_jobThread.joinable()) g_jobThread.join();
    const Config &cfg = cfg_;
    g_jobThread = std::thread([cams, &cfg, st, pre, next]() mutable {
        JobRunner r(cams, cfg, st, std::move(pre));
        r.setNext(next);
        r.run();
    });
}

void Server::handleLine(CtlClient &c, const std::string &line) {
    std::vector<std::string> w;
    std::stringstream        ss(line);
    std::string              x;
    while(ss >> x) w.push_back(x);
    if(w.empty()) { c.out += errJson("bad_request", "empty request") + "\n"; return; }
    if(w[0] == "status") {
        if(w.size() != 1) { c.out += errJson("bad_request", "status takes no options") + "\n"; return; }
        c.out += statusJson() + "\n";
    } else if(w[0] == "still" || w[0] == "record") {
        startJob(c, w, line);
    } else if(w[0] == "stop") {
        if(w.size() > 2 || (w.size() == 2 && w[1] != "record" && w[1] != "still")) { c.out += errJson("bad_request", "stop [record]") + "\n"; return; }
        std::lock_guard<std::mutex> lk(g_jobM);
        if(!g_job) { c.out += errJson("bad_request", "no job is running") + "\n"; return; }
        if(g_job->spec.kind != "record") { c.out += errJson("bad_request", "a still cannot be stopped; it ends by itself (max_wait_s)") + "\n"; return; }
        g_job->stopReq = true;
        g_job->clients.push_back(c.id);  // the done line comes to both connections
        c.pending++;
    } else {
        c.out += errJson("bad_request", "unknown command '" + w[0] + "' (status, still, record, stop)") + "\n";
    }
}

void Server::closeTap(Camera &cam, size_t i) {
    TapClient &t = cam.taps[i];
    if(t.slot >= 0) {
        std::lock_guard<std::mutex> lk(cam.m);
        cam.colorPool.unref(t.slot);
    }
    cam.tapSentGone += t.sent;
    cam.tapDroppedGone += t.dropped;
    close(t.fd);
    cam.taps.erase(cam.taps.begin() + long(i));
}

// The newest colour frame to every tap client that has nothing in flight; a client still sending the previous one
// skips it (counted). Frames the IO thread never saw in between (it woke once for several) count as dropped too.
void Server::dispatchTap(Camera &cam) {
    if(cam.taps.empty()) return;
    CountAllocs ca;
    int64_t c0 = threadCpuNs(), now = monoNs();
    {
        std::lock_guard<std::mutex> lk(cam.m);
        if(cam.chCount == 0 || cam.state != kStreaming) return;
        const ColorEnt &e = cam.chist[size_t((cam.colorN - 1) % cam.chist.size())];
        Slot &s = cam.colorPool.at(e.slot);
        for(auto &t: cam.taps) {
            if(t.haveSeen && e.n <= t.lastSeen) continue;
            if(t.haveSeen) t.dropped += e.n - t.lastSeen - 1;
            t.lastSeen = e.n;
            t.haveSeen = true;
            if(t.slot >= 0 || s.len == 0 || s.len > (8u << 20)) { t.dropped++; continue; }
            t.slot = e.slot;
            cam.colorPool.ref(t.slot);
            tapHeader(t.hdr, e.flags, uint16_t(e.w), uint16_t(e.h), uint32_t(e.n), e.flags & 1 ? uint64_t(e.captureNs) : 0, uint32_t(s.len));
            t.off = 0;
            t.total = 32 + s.len;
            t.lastProgress = now;
        }
    }
    for(size_t i = 0; i < cam.taps.size();) {
        TapClient &t = cam.taps[i];
        if(t.slot >= 0 && t.off == 0) sendTap(cam, t, now);
        if(t.dead) closeTap(cam, i);
        else ++i;
    }
    cam.tapCostNs += uint64_t(threadCpuNs() - c0);
    cam.tapCostN++;
}

void Server::sendTap(Camera &cam, TapClient &t, int64_t now) {
    CountAllocs ca;
    const uint8_t *payload = cam.colorPool.at(t.slot).buf.data();  // ours by reference
    size_t         plen    = t.total - 32;
    iovec          iov[2];
    int            n = 0;
    if(t.off < 32) { iov[n].iov_base = t.hdr + t.off; iov[n].iov_len = 32 - t.off; n++; }
    size_t poff = t.off > 32 ? t.off - 32 : 0;
    iov[n].iov_base = const_cast<uint8_t *>(payload + poff);
    iov[n].iov_len  = plen - poff;
    n++;
    msghdr mh{};
    mh.msg_iov    = iov;
    mh.msg_iovlen = size_t(n);
    ssize_t r     = sendmsg(t.fd, &mh, MSG_DONTWAIT | MSG_NOSIGNAL);
    if(r > 0) {
        t.off += size_t(r);
        t.lastProgress = now;
        if(t.off == t.total) {
            std::lock_guard<std::mutex> lk(cam.m);
            cam.colorPool.unref(t.slot);
            t.slot = -1;
            t.sent++;
        }
    } else if(r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        t.dead = true;  // gone; closeTap drops what it held
    }
}

// ---- the depth tap (protocol section 9) ----
void Server::closeDepth(Camera &cam, size_t i) {
    DepthClient &t = cam.depthTaps[i];
    {
        std::lock_guard<std::mutex> lk(cam.m);
        cam.colorPool.unref(t.color);
    }
    close(t.fd);
    cam.depthTaps.erase(cam.depthTaps.begin() + long(i));
}

// Reads what a client wrote: each full request replaces the one that waits.
void Server::readDepthRequest(DepthClient &t, int64_t now) {
    uint8_t buf[512];
    ssize_t n = recv(t.fd, buf, sizeof buf, MSG_DONTWAIT);
    if(n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) t.dead = true;
    for(ssize_t i = 0; i < n; ++i) {
        t.in[t.inLen++] = buf[i];
        if(t.inLen < 8) continue;
        t.inLen  = 0;
        t.nearNs = 0;
        for(int b = 0; b < 8; ++b) t.nearNs |= uint64_t(t.in[b]) << (8 * b);
        t.asked   = true;
        t.askedNs = now;
    }
}

// Answers one waiting request, if its picture is there; true when it did. One at a time: packing takes milliseconds on the
// robot, and the loop hands on new colour pictures (the operator's video) between two of them.
bool Server::dispatchDepth(Camera &cam) {
    bool waits = false;
    for(auto &t: cam.depthTaps) {
        if(!t.asked || t.total || t.dead) continue;
        cam.depthAsked = true;  // before looking, so a picture that comes meanwhile wakes the loop
        size_t most;
        {
            std::lock_guard<std::mutex> lk(cam.m);
            if(cam.state != kStreaming) { waits = true; break; }
            most = rvlMax(size_t(cam.dW) * size_t(cam.dH));
        }
        if(t.packed.size() < most) t.packed.resize(most);  // a client that came before the camera was opened: once
        CountAllocs ca;
        int64_t     c0 = threadCpuNs();
        DepthEnt    e;
        int64_t     colorNs  = 0;
        size_t      colorLen = 0;
        {
            std::lock_guard<std::mutex> lk(cam.m);
            cam.resolvePending(monoNs(), false);  // the last picture before the colour stopped: decided after a second
            const DepthEnt *p = cam.depthFor(t);
            if(!p) { waits = true; continue; }
            e = *p;
            cam.depthPool.ref(e.slot);
            if(e.color >= 0) colorLen = cam.colorPool.at(e.color).len;
            if(colorLen && colorLen <= (8u << 20) && takenNs(e.cm)) {
                colorNs = takenNs(e.cm);
                t.color = e.color;
                cam.colorPool.ref(t.color);
            } else {
                colorLen = 0;
            }
        }
        t.packedLen = rvlPack(reinterpret_cast<const uint16_t *>(cam.depthPool.at(e.slot).buf.data()), size_t(e.w) * size_t(e.h), t.packed.data());
        DepthHeader h;
        h.seq = uint32_t(e.seq); h.unitUm = uint32_t(std::lround(cam.depthScale * 1000));
        h.dw = uint16_t(e.w); h.dh = uint16_t(e.h);
        if(colorLen) { h.cw = uint16_t(e.cw); h.ch = uint16_t(e.ch); }
        h.depthNs = takenNs(e.m); h.colorNs = colorNs; h.receivedNs = e.m.mono; h.askedNs = t.askedNs; h.sentNs = monoNs();
        h.depthLen = uint32_t(t.packedLen); h.colorLen = uint32_t(colorLen);
        depthHeader(t.hdr, h);
        {
            std::lock_guard<std::mutex> lk(cam.m);
            cam.depthPool.unref(e.slot);
        }
        t.asked = false;
        t.next  = e.seq + 1;
        t.off   = 0;
        t.total = kDepthHeader + t.packedLen + colorLen;
        t.lastProgress = h.sentNs;
        cam.depthTapCostN++;
        cam.depthTapCostNs += uint64_t(threadCpuNs() - c0);
        sendDepth(cam, t);
        return true;  // depthAsked stays as it is: the loop comes back at once
    }
    cam.depthAsked = waits;
    return false;
}

void Server::sendDepth(Camera &cam, DepthClient &t) {
    CountAllocs ca;
    int64_t     c0 = threadCpuNs();
    iovec       part[3];
    part[0].iov_base = t.hdr;
    part[0].iov_len  = kDepthHeader;
    part[1].iov_base = t.packed.data();
    part[1].iov_len  = t.packedLen;
    part[2].iov_base = t.color >= 0 ? cam.colorPool.at(t.color).buf.data() : nullptr;  // ours by reference
    part[2].iov_len  = t.total - kDepthHeader - t.packedLen;
    iovec  iov[3];
    size_t n = 0, skip = t.off;
    for(iovec &p: part) {
        size_t cut = std::min(skip, p.iov_len);
        skip -= cut;
        if(cut == p.iov_len) continue;
        iov[n].iov_base  = static_cast<uint8_t *>(p.iov_base) + cut;
        iov[n++].iov_len = p.iov_len - cut;
    }
    msghdr mh{};
    mh.msg_iov    = iov;
    mh.msg_iovlen = n;
    ssize_t r     = sendmsg(t.fd, &mh, MSG_DONTWAIT | MSG_NOSIGNAL);
    if(r > 0) {
        t.off += size_t(r);
        t.lastProgress = monoNs();
        if(t.off == t.total) {
            t.total = 0;
            cam.depthTapSent++;
            std::lock_guard<std::mutex> lk(cam.m);
            cam.colorPool.unref(t.color);
            t.color = -1;
        }
    } else if(r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        t.dead = true;
    }
    cam.depthTapCostNs += uint64_t(threadCpuNs() - c0);
}

void Server::loop() {
    bool depthMore = false;  // a depth picture was just handed on: another may be waiting
    std::vector<pollfd> pf;
    std::vector<std::pair<uint64_t, std::string>> out;
    char buf[4096];
    while(!g_stop) {
        pf.clear();
        pf.push_back(pollfd{g_wakeFd, POLLIN, 0});
        pf.push_back(pollfd{ctl_, POLLIN, 0});
        for(auto &c: cams_) pf.push_back(pollfd{c->tapListen, POLLIN, 0});
        for(auto &c: cams_) pf.push_back(pollfd{c->depthListen, POLLIN, 0});
        size_t ctlBase = pf.size();
        for(auto &c: ctls_) pf.push_back(pollfd{c.fd, short((c.eof || c.closing || c.out.size() >= kCtlOutHigh ? 0 : POLLIN) | (c.out.empty() ? 0 : POLLOUT)), 0});
        size_t tapBase = pf.size();
        for(auto &cam: cams_)
            for(auto &t: cam->taps) pf.push_back(pollfd{t.fd, short(POLLIN | (t.slot >= 0 ? POLLOUT : 0)), 0});
        size_t depthBase = pf.size();
        for(auto &cam: cams_)
            for(auto &t: cam->depthTaps) pf.push_back(pollfd{t.fd, short(POLLIN | (t.total ? POLLOUT : 0)), 0});
        int r = poll(pf.data(), nfds_t(pf.size()), depthMore ? 0 : 200);
        if(r < 0 && errno != EINTR) { std::cerr << "poll: " << strerror(errno) << std::endl; break; }
        int64_t now = monoNs();
        if(pf[0].revents & POLLIN) {
            uint64_t v;
            ssize_t  n = read(g_wakeFd, &v, sizeof v);
            (void)n;
        }
        // Job results to their connections (gone ones: the result is in status's last_job).
        out.clear();
        {
            std::lock_guard<std::mutex> lk(g_outM);
            out.swap(g_out);
        }
        for(auto &o: out)
            for(auto &c: ctls_)
                if(c.id == o.first) {
                    c.out += o.second + "\n";
                    if(c.pending > 0) c.pending--;
                }
        // Control clients.
        for(size_t i = 0; i < ctls_.size(); ++i) {
            CtlClient &c  = ctls_[i];
            short      ev = pf[ctlBase + i].revents;
            if(!c.eof && !c.closing && c.out.size() < kCtlOutHigh && (ev & (POLLIN | POLLHUP | POLLERR))) {
                ssize_t n = recv(c.fd, buf, sizeof buf, MSG_DONTWAIT);
                if(n < 0 && errno != EAGAIN && errno != EINTR) { c.closing = true; c.out.clear(); continue; }
                if(n == 0) c.eof = true;  // its side is shut; it may still read (the final line of the job it sent)
                if(n > 0) { c.in.append(buf, size_t(n)); c.lastActive = now; }
            } else if((c.eof || c.closing || c.out.size() >= kCtlOutHigh) && (ev & (POLLHUP | POLLERR))) {
                c.closing = true;  // gone altogether: nothing more can reach it
                c.out.clear();
                continue;
            }
            size_t nl;
            while(!c.closing && c.out.size() < kCtlOutHigh && (nl = c.in.find('\n')) != std::string::npos) {
                std::string line = c.in.substr(0, nl);
                c.in.erase(0, nl + 1);
                if(!line.empty() && line.back() == '\r') line.pop_back();
                if(line.size() > 1024) { c.out += errJson("bad_request", "a request is at most 1024 bytes") + "\n"; c.closing = true; break; }
                handleLine(c, line);
            }
            if(!c.closing && c.in.find('\n') == std::string::npos && c.in.size() > 1024) {
                c.out += errJson("bad_request", "a request is at most 1024 bytes") + "\n";
                c.closing = true;
                c.in.clear();
            }
            if(c.eof && !c.closing && c.pending == 0 && c.in.find('\n') == std::string::npos) c.closing = true;  // flushes, then closes
            if(!c.closing && c.pending == 0 && now - c.lastActive > kCtlIdleNs) {
                std::cerr << "control client " << c.id << ": idle for " << kCtlIdleNs / 1000000000LL << " s: closed" << std::endl;
                c.closing = true;
                c.out.clear();
            }
        }
        for(auto &c: ctls_) {
            while(!c.out.empty()) {
                ssize_t n = send(c.fd, c.out.data(), c.out.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
                if(n > 0) { c.out.erase(0, size_t(n)); c.lastActive = now; }
                else {
                    if(n < 0 && errno != EAGAIN && errno != EINTR) { c.out.clear(); c.closing = true; }
                    break;
                }
            }
        }
        for(size_t i = 0; i < ctls_.size();) {
            if(ctls_[i].closing && ctls_[i].out.empty()) {
                close(ctls_[i].fd);
                ctls_.erase(ctls_.begin() + long(i));
            } else {
                ++i;
            }
        }
        // Tap clients: hang-ups, partial sends, stalls.
        size_t k = tapBase;
        for(auto &cam: cams_) {
            for(auto &t: cam->taps) {
                short ev = k < pf.size() ? pf[k].revents : 0;
                ++k;
                if(ev & (POLLIN | POLLHUP | POLLERR)) {
                    ssize_t n = recv(t.fd, buf, sizeof buf, MSG_DONTWAIT);  // a reader never writes: anything is discarded
                    if(n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR)) t.dead = true;
                }
                if(!t.dead && t.slot >= 0 && (ev & POLLOUT)) sendTap(*cam, t, now);
                if(!t.dead && t.slot >= 0 && now - t.lastProgress > 5000000000LL) {
                    std::cerr << "[" << cam->label << "] tap client accepted nothing for 5 s: disconnected" << std::endl;
                    t.dead = true;
                }
            }
            for(size_t i = 0; i < cam->taps.size();) {
                if(cam->taps[i].dead) closeTap(*cam, i);
                else ++i;
            }
        }
        for(auto &cam: cams_)
            if(cam->tapNew.exchange(false)) dispatchTap(*cam);
        // Depth clients: requests, hang-ups, partial sends, stalls; then at most one new picture (dispatchDepth).
        k = depthBase;
        for(auto &cam: cams_) {
            for(auto &t: cam->depthTaps) {
                short ev = pf[k++].revents;
                if(ev & (POLLIN | POLLHUP | POLLERR)) readDepthRequest(t, monoNs());
                if(!t.dead && t.total && (ev & POLLOUT)) sendDepth(*cam, t);
                if(!t.dead && t.total && now - t.lastProgress > 5000000000LL) {
                    std::cerr << "[" << cam->label << "] depth client accepted nothing for 5 s: disconnected" << std::endl;
                    t.dead = true;
                }
            }
        }
        depthMore = false;
        for(auto &cam: cams_) depthMore = depthMore || dispatchDepth(*cam);
        for(auto &cam: cams_)
            for(size_t i = 0; i < cam->depthTaps.size();) {
                if(cam->depthTaps[i].dead) closeDepth(*cam, i);
                else ++i;
            }
        // New connections.
        if(pf[1].revents & POLLIN) {
            for(;;) {
                int fd = accept4(ctl_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
                if(fd < 0) break;
                if(ctls_.size() >= kMaxCtlClients) {
                    std::string m = errJson("busy", "too many control connections (" + std::to_string(kMaxCtlClients) + ")") + "\n";
                    ssize_t     n = send(fd, m.data(), m.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
                    (void)n;
                    close(fd);
                    continue;
                }
                CtlClient c;
                c.fd         = fd;
                c.id         = nextId_++;
                c.lastActive = now;
                ctls_.push_back(c);
            }
        }
        for(size_t i = 0; i < cams_.size(); ++i) {
            if(!(pf[2 + i].revents & POLLIN)) continue;
            Camera &cam = *cams_[i];
            for(;;) {
                int fd = accept4(cam.tapListen, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
                if(fd < 0) break;
                if(cam.taps.size() >= 8) {
                    std::cerr << "[" << cam.label << "] tap: 8 clients already, refused one" << std::endl;
                    close(fd);
                    continue;
                }
                TapClient t;
                t.fd = fd;
                t.lastProgress = now;
                cam.taps.push_back(t);
            }
        }
        for(size_t i = 0; i < cams_.size(); ++i) {
            if(!(pf[2 + cams_.size() + i].revents & POLLIN)) continue;
            Camera &cam = *cams_[i];
            for(;;) {
                int fd = accept4(cam.depthListen, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
                if(fd < 0) break;
                if(cam.depthTaps.size() >= kMaxDepthClients) {
                    std::cerr << "[" << cam.label << "] depth tap: " << kMaxDepthClients << " clients already, refused one" << std::endl;
                    close(fd);
                    continue;
                }
                DepthClient t;
                t.fd = fd;
                {
                    std::lock_guard<std::mutex> lk(cam.m);
                    t.packed.resize(rvlMax(size_t(cam.dW) * size_t(cam.dH)));
                }
                cam.depthTaps.push_back(std::move(t));
            }
        }
    }
}

// ---- the replay source (docs/femtod-protocol.md section 7) ---------------------------------------------------------
bool readPng16(const std::string &path, std::vector<uint8_t> &out, int &w, int &h) {
    FILE *fp = fopen(path.c_str(), "rb");
    if(!fp) return false;
    png_structp png  = png_create_read_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    png_infop   info = png ? png_create_info_struct(png) : nullptr;
    if(!png || !info || setjmp(png_jmpbuf(png))) {
        if(png) png_destroy_read_struct(&png, info ? &info : nullptr, nullptr);
        fclose(fp);
        return false;
    }
    png_init_io(png, fp);
    png_read_info(png, info);
    png_uint_32 pw, ph;
    int         depth, ctype;
    png_get_IHDR(png, info, &pw, &ph, &depth, &ctype, nullptr, nullptr, nullptr);
    bool ok = depth == 16 && ctype == PNG_COLOR_TYPE_GRAY;
    if(ok) {
        png_set_swap(png);  // to our little-endian buffer
        w = int(pw);
        h = int(ph);
        out.resize(size_t(w) * size_t(h) * 2);
        for(int y = 0; y < h; ++y) png_read_row(png, out.data() + size_t(y) * size_t(w) * 2, nullptr);
    }
    png_destroy_read_struct(&png, &info, nullptr);
    fclose(fp);
    return ok;
}

bool readFile(const std::string &path, std::vector<uint8_t> &out) {
    std::ifstream in(path, std::ios::binary);
    if(!in) return false;
    out.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    return true;
}

// The pictures an index CSV lists, in order (rows with a file only), with their stamps.
struct IndexRow {
    std::string file;
    Meta        m;
};
std::vector<IndexRow> indexRows(const std::string &csv) {
    std::vector<IndexRow> rows;
    std::ifstream in(csv);
    std::string   line;
    if(!std::getline(in, line)) return rows;
    auto cells = [](const std::string &l) {
        std::vector<std::string> v;
        std::stringstream ss(l);
        std::string       x;
        while(std::getline(ss, x, ',')) v.push_back(trim(x));
        return v;
    };
    std::vector<std::string> head = cells(line);
    while(std::getline(in, line)) {
        std::vector<std::string> v = cells(line);
        auto cell = [&](const char *name) {
            size_t col = size_t(std::find(head.begin(), head.end(), name) - head.begin());
            return col < v.size() ? v[col] : std::string();
        };
        auto num = [&](const char *name) { return strtoll(cell(name).c_str(), nullptr, 10); };
        IndexRow r;
        r.file = cell("file");
        if(r.file.empty()) continue;
        r.m.sdkIndex = uint64_t(num("sdk_index")); r.m.devUs = uint64_t(num("device_ts_us")); r.m.sysUs = uint64_t(num("system_ts_us"));
        r.m.glbUs = uint64_t(num("global_ts_us")); r.m.mono = num("host_mono_ns"); r.m.real = num("host_realtime_ns");
        rows.push_back(r);
    }
    return rows;
}

// One picture of a recording, for --replay-pace recorded: its stamps, and where its bytes are.
struct ReplayRow {
    Meta   m;
    char   kind;  // d, c or i: ReplayCam's depth, color or ir
    size_t i;
};
struct ReplayCam {
    std::string                       label, serial, dir, calib;
    std::vector<std::vector<uint8_t>> depth, color, ir;
    std::vector<ReplayRow>            rows;  // all of them, by the time they came
    int                               dw = 0, dh = 0, cw = 0, ch = 0, iw = 0, ih = 0;
    void add(std::vector<std::vector<uint8_t>> &to, std::vector<uint8_t> &&data, Meta m, char kind) {
        m.bytes = uint32_t(data.size());
        to.push_back(std::move(data));
        rows.push_back(ReplayRow{m, kind, to.size() - 1});
    }
};

bool loadReplayCam(const std::string &dir, ReplayCam &rc, std::string &err) {
    rc.dir = dir;
    for(auto &row: indexRows(dir + "/index_depth.csv")) {
        const std::string &f = row.file;
        std::vector<uint8_t> d;
        int w = 0, h = 0;
        if(!readPng16(dir + "/" + f, d, w, h)) { err = dir + "/" + f + ": not a 16-bit grey PNG"; return false; }
        if(rc.depth.empty()) { rc.dw = w; rc.dh = h; }
        if(w != rc.dw || h != rc.dh) { err = dir + "/" + f + ": size differs from the first depth frame"; return false; }
        rc.add(rc.depth, std::move(d), row.m, 'd');
    }
    if(rc.depth.empty()) { err = dir + ": no depth frames in index_depth.csv"; return false; }
    for(auto &row: indexRows(dir + "/index_color.csv")) {
        const std::string &f = row.file;
        std::vector<uint8_t> c;
        int w = 0, h = 0;
        if(!readFile(dir + "/" + f, c) || !jpegSize(c.data(), c.size(), w, h)) { err = dir + "/" + f + ": not a JPEG"; return false; }
        rc.cw = w; rc.ch = h;
        rc.add(rc.color, std::move(c), row.m, 'c');
    }
    for(auto &row: indexRows(dir + "/index_ir.csv")) {
        const std::string &f = row.file;
        std::vector<uint8_t> d;
        int w = 0, h = 0;
        if(!readPng16(dir + "/" + f, d, w, h)) { err = dir + "/" + f + ": not a 16-bit grey PNG"; return false; }
        rc.iw = w; rc.ih = h;
        rc.add(rc.ir, std::move(d), row.m, 'i');
    }
    std::sort(rc.rows.begin(), rc.rows.end(), [](const ReplayRow &a, const ReplayRow &b) { return a.m.mono != b.m.mono ? a.m.mono < b.m.mono : a.kind != b.kind ? a.kind < b.kind : a.i < b.i; });
    std::vector<uint8_t> cal;
    if(readFile(dir + "/calibration.json", cal)) {
        rc.calib.assign(cal.begin(), cal.end());
        auto p = rc.calib.find("\"serial\"");
        if(p != std::string::npos) {
            auto q = rc.calib.find('"', rc.calib.find(':', p) + 1);
            auto e = rc.calib.find('"', q + 1);
            if(q != std::string::npos && e != std::string::npos) rc.serial = rc.calib.substr(q + 1, e - q - 1);
        }
    }
    return true;
}

void sleepUntil(int64_t t) {
    timespec ts{time_t(t / 1000000000LL), long(t % 1000000000LL)};
    while(clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {}
}

// Plays one camera's recorded frames in a loop: depth at depthFps, colour at colorFps, IR beside depth while a job
// wants it, with device stamps from the schedule and fresh host stamps, through the same frame path as the SDK's.
void replayRun(Camera &cam, ReplayCam &rc, double depthFps, int colorFps) {
    const uint64_t devBase = 1000000000000ULL;  // the replayed camera's device clock starts at 10^12 us
    int64_t        t0      = monoNs() + 20000000LL;
    uint64_t       i = 0, j = 0;
    bool           haveColor = !rc.color.empty();
    while(!g_stop) {
        int64_t td = t0 + int64_t(double(i) * 1e9 / depthFps);
        int64_t tc = haveColor ? t0 + int64_t(double(j) * 1e9 / colorFps) : INT64_MAX;
        sleepUntil(std::min(td, tc));
        if(g_stop) break;
        int64_t now = monoNs(), real = clockNs(CLOCK_REALTIME);
        if(tc <= td) {
            const auto &c = rc.color[size_t(j % rc.color.size())];
            Meta m;
            m.sdkIndex = j + 1; m.devUs = devBase + uint64_t(tc - t0) / 1000; m.sysUs = m.glbUs = uint64_t(real / 1000); m.mono = now; m.real = real;
            m.bytes = uint32_t(c.size());
            cam.pushColor(m, c.data(), c.size(), rc.cw, rc.ch);
            j++;
        }
        if(td <= tc) {
            const auto &d = rc.depth[size_t(i % rc.depth.size())];
            Meta m;
            m.sdkIndex = i + 1; m.devUs = devBase + uint64_t(td - t0) / 1000; m.sysUs = m.glbUs = uint64_t(real / 1000); m.mono = now; m.real = real;
            m.bytes = uint32_t(d.size());
            if(cam.irWanted != cam.irOn) cam.irOn = cam.irWanted.load();  // "switching the IR stream" takes no time here
            if(cam.irOn && !rc.ir.empty()) {
                const auto &r = rc.ir[size_t(i % rc.ir.size())];
                Meta mi = m;
                mi.bytes = uint32_t(r.size());
                cam.pushIr(mi, r.data(), r.size(), rc.iw, rc.ih);
            }
            cam.pushDepth(m, d.data(), d.size(), rc.dw, rc.dh);
            i++;
        }
    }
}

// Plays one camera's recording once, each picture when it came (docs/femtod-protocol.md section 7). Only CLOCK_MONOTONIC is
// moved: the wall clock's stamps stay the recording's, so global - (realtime - monotonic) is the recorded stamp + shift.
void replayRecorded(Camera &cam, ReplayCam &rc, int64_t shift) {
    for(auto &r: rc.rows) {
        Meta m = r.m;
        m.mono += shift;
        for(int64_t now; !g_stop && (now = monoNs()) < m.mono;) sleepUntil(std::min<int64_t>(m.mono, now + 200000000LL));  // a stop is not kept waiting
        if(g_stop) return;
        if(cam.irWanted != cam.irOn) cam.irOn = cam.irWanted.load();
        if(r.kind == 'c') cam.pushColor(m, rc.color[r.i].data(), rc.color[r.i].size(), rc.cw, rc.ch);
        else if(r.kind == 'd') cam.pushDepth(m, rc.depth[r.i].data(), rc.depth[r.i].size(), rc.dw, rc.dh);
        else if(cam.irOn) cam.pushIr(m, rc.ir[r.i].data(), rc.ir[r.i].size(), rc.iw, rc.ih);
    }
}

// ---- the live source: the Femto Bolts through Orbbec SDK v1 ---------------------------------------------------------
#ifndef FEMTOD_NO_SDK
// The USB port a camera with this serial sits on, from sysfs ("2-1.4.3" -> "1.4.3"); "" when not found.
std::string usbPortOf(const std::string &serial) {
    std::string port;
    DIR *d = opendir("/sys/bus/usb/devices");
    if(!d) return port;
    while(dirent *e = readdir(d)) {
        std::string n = e->d_name;
        if(n.empty() || n[0] == '.' || n.find(':') != std::string::npos) continue;
        std::ifstream f("/sys/bus/usb/devices/" + n + "/serial");
        std::string   s;
        if(f && std::getline(f, s) && trim(s) == serial) {
            auto dash = n.find('-');
            port      = dash == std::string::npos ? n : n.substr(dash + 1);
            break;
        }
    }
    closedir(d);
    return port;
}

// femto-record's options from the service's config: the same settings, sync and profile code as a manual recording.
Args argsFrom(const Config &cfg) {
    Args a;
    a.fps       = cfg.depthFps;
    a.depthMode = cfg.depthMode;
    a.colorW    = cfg.colorW;
    a.colorH    = cfg.colorH;
    a.irEvery   = 0;
    a.softFilter  = cfg.softFilter;
    a.softMaxDiff = cfg.softMaxDiff;
    a.softSpeckle = cfg.softSpeckle;
    a.props       = cfg.props;
    a.syncRoles   = cfg.syncRoles;
    a.depthDelays = cfg.depthDelays;
    a.tempEveryS  = 0;
    for(auto &kv: cfg.labels) a.portMap += (a.portMap.empty() ? "" : ",") + kv.first + "=" + kv.second;
    return a;
}

class SdkSource {
public:
    SdkSource(const Config &cfg, std::vector<std::unique_ptr<Camera>> &cams) : cfg_(cfg), cams_(cams), base_(argsFrom(cfg)) {
        for(auto &kv: cfg.labels) labels_[kv.first] = kv.second;
        mode_ = findDepthMode(cfg.depthMode);
        slots_.resize(cams.size());
    }
    void run();    // the manager thread: opens, watches and reopens the cameras until g_stop
    void closeAll();

private:
    struct Live {
        std::unique_ptr<Cam> c;
        bool                 open = false, irRunning = false;
        int64_t              openedMono = 0, lastTemp = 0;
        std::string          lastWhy;
        int                  fails = 0;
    };
    bool open(Camera &cam, Live &L, std::shared_ptr<ob::DeviceList> list, uint32_t idx);
    bool tryOpen(Camera &cam, Live &L, std::shared_ptr<ob::DeviceList> list, uint32_t idx, const Args &a, std::string &why);
    bool startPipe(Camera &cam, Live &L, const Args &a, bool ir, std::string &why, bool fresh = false);
    void close(Camera &cam, Live &L, int state, const std::string &why);
    void onFs(Camera &cam, Live &L, std::shared_ptr<ob::FrameSet> fs);
    void refreshCalibration(Camera &cam, Live &L, const Args &a);

    const Config                          &cfg_;
    std::vector<std::unique_ptr<Camera>>  &cams_;
    Args                                   base_;
    std::map<std::string, std::string>     labels_;
    const DepthMode                       *mode_ = nullptr;
    std::vector<Live>                      slots_;
    ob::Context                           *ctx_ = nullptr;
};

void SdkSource::refreshCalibration(Camera &cam, Live &L, const Args &a) {
    std::ostringstream o;
    try { writeCalibrationTo(o, *L.c, a); } catch(ob::Error &e) { o.str(""); o << "{\"error\":\"" << jsonEsc(E_MSG(e)) << "\"}\n"; }
    std::lock_guard<std::mutex> lk(cam.m);
    cam.calibration = o.str();
}

// Never throws: an SDK error anywhere in it (a device that just vanished: the Pipeline's constructor, enableStream, the
// aggregate mode) is a refusal with its reason, which the manager turns into a reopen.
bool SdkSource::startPipe(Camera &cam, Live &L, const Args &a, bool ir, std::string &why, bool fresh) {
  try {
    Cam &c = *L.c;
    Args a2 = a;
    a2.irEvery = ir ? 1 : 0;
    c.pipe = std::make_shared<ob::Pipeline>(c.dev);
    c.cfg  = std::make_shared<ob::Config>();
    c.pIr.reset();
    if(!configure(c, a2, &why)) {
        std::cerr << why << std::endl;
        return false;
    }
    // Each frame on its own (the service pairs depth with colour by device time itself, at any two rates).
    try { c.cfg->setFrameAggregateOutputMode(OB_FRAME_AGGREGATE_OUTPUT_DISABLE); }
    catch(ob::Error &e) {
        std::cerr << "[" << c.label << "] aggregate mode DISABLE refused (" << E_MSG(e) << "): ANY_SITUATION" << std::endl;
        c.cfg->setFrameAggregateOutputMode(OB_FRAME_AGGREGATE_OUTPUT_ANY_SITUATION);
    }
    // The ring and pools before the first frame can arrive (sized once). A new open also drops the last stream's frames and
    // clock map; an IR restart keeps them (same device clock, and a still's pre-request frames stay usable).
    if(fresh) cam.allocate(int(P_W(c.pDepth)), int(P_H(c.pDepth)), a.colorFps > 0 ? a.colorFps : cfg_.depthFps);
    else cam.ensureSized(int(P_W(c.pDepth)), int(P_H(c.pDepth)));
    Live *lp = &L;
    Camera *cp = &cam;
    try {
        c.pipe->start(c.cfg, [this, cp, lp](std::shared_ptr<ob::FrameSet> fs) { onFs(*cp, *lp, fs); });
    } catch(ob::Error &e) {
        why = std::string("pipeline start: ") + E_MSG(e);
        return false;
    }
    c.started = true;
    if(c.kind == "femto-bolt" && a.softFilter != "keep") {  // the stream's start turns it back on (femto-record's note)
        try { c.dev->setBoolProperty(static_cast<OBPropertyID>(24), a.softFilter == "on"); }
        catch(ob::Error &e) { std::cerr << "[" << c.label << "] soft filter after start refused: " << E_MSG(e) << std::endl; }
    }
    L.irRunning = ir;
    cam.irOn    = ir;
    {
        std::lock_guard<std::mutex> lk(cam.m);
        cam.profDepth = c.pDepth ? profStr(c.pDepth) : "";
        cam.profColor = c.pColor ? profStr(c.pColor) : "off";
        cam.profIr    = c.pIr ? profStr(c.pIr) : "off";
    }
    refreshCalibration(cam, L, a2);
    return true;
  } catch(ob::Error &e) {
    why = std::string("SDK: ") + E_MSG(e);
  } catch(std::exception &e) {
    why = std::string("error: ") + e.what();
  }
  std::cerr << "[" << cam.label << "] " << why << std::endl;
  return false;
}

bool SdkSource::tryOpen(Camera &cam, Live &L, std::shared_ptr<ob::DeviceList> list, uint32_t idx, const Args &a, std::string &why) {
    L.c.reset(new Cam);
    Cam &c = *L.c;
    try {
        c.dev = list->getDevice(idx);
    } catch(ob::Error &e) {
        why = std::string("held by another process? ") + E_MSG(e);
        cam.state = kBusy;
        return false;
    }
    std::map<std::string, std::string> labels = labels_;
    if(setupCam(c, a, mode_, labels, int(idx)) != 0) { why = "the sync configuration asked for could not be set"; return false; }
    if(c.usbPower >= 0 && c.usbPower < 3 && c.dcPower == 0) {
        why = "UNDERPOWERED: usb power state " + std::to_string(c.usbPower) + ", no DC 12 V: depth cannot start";
        cam.state = kMissing;
        return false;
    }
    if(!applySettings(c, a)) { why = "a setting asked for could not be applied"; return false; }
    if(!startPipe(cam, L, a, false, why, true)) return false;
    return true;
}

bool SdkSource::open(Camera &cam, Live &L, std::shared_ptr<ob::DeviceList> list, uint32_t idx) {
    // Different depth and colour rates need free-run (ObTypes.h: in FREE_RUN "the Color and Depth can be set to different
    // frame rates"; STANDALONE, PRIMARY and SECONDARY want them equal). A camera given a hardware-sync role runs both
    // at depth_fps; so does one whose SDK refuses free-run or the colour rate: logged, and in status's rate_note.
    std::string role = perLabel(cfg_.syncRoles, cam.label);
    bool        wantDiff = cfg_.colorFps != cfg_.depthFps;
    std::string why;
    cam.state = kOpening;
    if(wantDiff && (role == "primary" || role == "secondary")) {
        std::lock_guard<std::mutex> lk(cam.m);
        cam.rateNote = "sync role " + role + " needs equal rates: colour runs at depth_fps";
        wantDiff     = false;
    }
    if(wantDiff) {
        Args a = base_;
        a.colorFps = cfg_.colorFps;
        if(role.empty()) a.syncMode = "free-run";
        if(tryOpen(cam, L, list, idx, a, why)) {
            std::lock_guard<std::mutex> lk(cam.m);
            cam.rateNote.clear();
            cam.syncRole    = L.c->syncRole;
            cam.restoreNote = "nothing changed";
            return true;
        }
        if(cam.state == kBusy || cam.state == kMissing) { close(cam, L, cam.state, why); return false; }
        std::cerr << "[" << cam.label << "] colour at " << cfg_.colorFps << " fps beside depth at " << cfg_.depthFps << " fps refused (" << why
                  << "): FALLING BACK to both at " << cfg_.depthFps << " fps" << std::endl;
        close(cam, L, kOpening, why);
        {
            std::lock_guard<std::mutex> lk(cam.m);
            cam.rateNote = "different rates refused (" + why + "): colour runs at depth_fps";
        }
        list = nullptr;  // the device was released: query again
        auto l2 = ctx_->queryDeviceList();
        idx     = UINT32_MAX;
        for(uint32_t i = 0; i < DL_COUNT(l2); ++i)
            if(std::string(DL_SERIAL(l2, i)) == cam.serial) idx = i;
        if(idx == UINT32_MAX) { close(cam, L, kMissing, "gone from the USB bus during the fallback"); return false; }
        list = l2;
    }
    if(tryOpen(cam, L, list, idx, base_, why)) {
        std::lock_guard<std::mutex> lk(cam.m);
        cam.syncRole = L.c->syncRole;
        return true;
    }
    // Present but not streaming: busy when another process holds it (the SDK cannot open or start it), else opening with
    // the reason (a refused setting, no profile as asked).
    int st = cam.state == kBusy || cam.state == kMissing ? int(cam.state) : why.compare(0, 14, "pipeline start") == 0 ? kBusy : kOpening;
    close(cam, L, st, why);
    return false;
}

void SdkSource::close(Camera &cam, Live &L, int state, const std::string &why) {
    if(L.c) {
        if(L.c->started) {
            try { L.c->pipe->stop(); }
            catch(ob::Error &e) { std::cerr << "[" << cam.label << "] stop: " << E_MSG(e) << std::endl; }
            catch(...) { std::cerr << "[" << cam.label << "] stop: an exception" << std::endl; }
            L.c->started = false;
        }
        try { restoreCam(*L.c); }
        catch(ob::Error &e) { L.c->restoreNote = E_MSG(e); }
        catch(std::exception &e) { L.c->restoreNote = e.what(); }
        catch(...) { L.c->restoreNote = "an exception while setting back"; }
        {
            std::lock_guard<std::mutex> lk(cam.m);
            cam.restoreNote = L.c->restoreNote;
        }
        L.c.reset();
    }
    L.open = L.irRunning = false;
    cam.irOn = false;
    if(why != L.lastWhy || state != cam.state) std::cerr << "[" << cam.label << "] " << stateName(state) << ": " << why << std::endl;
    L.lastWhy = why;
    cam.setState(state, why);
}

void SdkSource::onFs(Camera &cam, Live &L, std::shared_ptr<ob::FrameSet> fs) {
    (void)L;
    int64_t mono = clockNs(CLOCK_MONOTONIC), real = clockNs(CLOCK_REALTIME);
    try {
        auto meta = [&](const std::shared_ptr<ob::Frame> &f) {
            Meta m;
            m.sdkIndex = F_INDEX(f); m.devUs = F_TS(f); m.sysUs = F_SYS(f);
            try { m.glbUs = F_GLB(f); } catch(...) {}
            m.mono = mono; m.real = real; m.bytes = uint32_t(F_SIZE(f));
            return m;
        };
        auto col = fs->getFrame(OB_FRAME_COLOR), d = fs->getFrame(OB_FRAME_DEPTH), ir = fs->getFrame(OB_FRAME_IR);
        // Colour first: its device stamp is 3-4 ms before its depth's (12-15), so the pairing resolves at once.
        if(col && F_FMT(col) == OB_FORMAT_MJPG) {
            auto v = col->as<ob::VideoFrame>();
            cam.pushColor(meta(col), F_DATA(col), F_SIZE(col), int(V_W(v)), int(V_H(v)));
        }
        if(ir && cam.irOn) {
            auto v = ir->as<ob::VideoFrame>();
            if(F_SIZE(ir) >= size_t(V_W(v)) * V_H(v) * 2) cam.pushIr(meta(ir), F_DATA(ir), F_SIZE(ir), int(V_W(v)), int(V_H(v)));
        }
        if(d) {
            auto v = d->as<ob::VideoFrame>();
            try {
                float sc = d->as<ob::DepthFrame>()->getValueScale();
                std::lock_guard<std::mutex> lk(cam.m);
                if(sc != cam.depthScale) { cam.depthScale = sc; cam.depthScaleChanges++; }
            } catch(ob::Error &) {}
            if(F_SIZE(d) >= size_t(V_W(v)) * V_H(v) * 2) cam.pushDepth(meta(d), F_DATA(d), F_SIZE(d), int(V_W(v)), int(V_H(v)));
        }
    } catch(ob::Error &e) {
        std::cerr << "[" << cam.label << "] frame: " << E_MSG(e) << std::endl;
    }
}

void SdkSource::run() {
    ob::Context::setLoggerSeverity(OB_LOG_SEVERITY_WARN);
    ob::Context ctx;
    ctx_ = &ctx;
    // However run() ends (g_stop, or an exception that got this far), the cameras are closed (their pipelines stopped,
    // free-run, sync and the soft filter set back) before ctx goes: declared after it, so destroyed first. Without it a
    // pipeline in slots_ could outlive the context and call back into this object.
    struct CloseAll {
        SdkSource *s;
        ~CloseAll() {
            try { s->closeAll(); } catch(...) {}
            s->ctx_ = nullptr;
        }
    } closeOnExit{this};
    for(auto &cp: cams_) {
        cp->depthScale = 1.f;
        cp->depthScaleChanges = 0;
    }
    int64_t next = 0;
    while(!g_stop) {
        int64_t now = monoNs();
        if(now < next) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }
        next = now + 1000000000LL;  // the 1 s retry (protocol section 1)
        std::shared_ptr<ob::DeviceList> list;
        for(size_t i = 0; i < cams_.size(); ++i) {
            Camera &cam = *cams_[i];
            Live   &L   = slots_[i];
            if(L.open) {
              // An SDK error here (a device that vanished under the IR restart, the temperature read) closes the camera
              // for the 1 s reopen, like the watchdog; it never ends the manager thread (which would leave both cameras
              // in `opening` with nothing reopening them while status still answered).
              try {
                // The watchdog: no depth for 3 s (unplugged, lost power, the SDK stalled) closes it for a reopen.
                int64_t last;
                {
                    std::lock_guard<std::mutex> lk(cam.m);
                    last = std::max(cam.sd.lastMono, L.openedMono);
                }
                if(now - last > 3000000000LL) {
                    close(cam, L, kOpening, "no depth frame for 3 s: reopening");
                    continue;
                }
                // IR on for a job that asks for it, off after: a stream restart with the IR profile (about a second). Off
                // only between jobs: a job accepted in the second after an IR job ended keeps IR running to its end rather
                // than losing about a second of frames to the restart in the middle of it (IR not asked for is not written).
                bool jobRunning;
                {
                    std::lock_guard<std::mutex> lk(g_jobM);
                    jobRunning = bool(g_job);
                }
                if(cam.irWanted != L.irRunning && (cam.irWanted || !jobRunning)) {
                    bool want = cam.irWanted;
                    std::cerr << "[" << cam.label << "] IR " << (want ? "on" : "off") << ": restarting the stream" << std::endl;
                    try { L.c->pipe->stop(); } catch(ob::Error &) {}
                    L.c->started = false;
                    Args a = base_;
                    if(!cam.rateNote.empty() || cfg_.colorFps == cfg_.depthFps) a.colorFps = 0;
                    else a.colorFps = cfg_.colorFps;
                    std::string why;
                    if(!startPipe(cam, L, a, want, why)) {
                        close(cam, L, kOpening, "restart for IR failed: " + why);
                        continue;
                    }
                    L.openedMono = monoNs();
                }
                if(now - L.lastTemp > 5000000000LL) {
                    L.lastTemp = now;
                    OBDeviceTemperature t;
                    if(readTemperature(L.c->dev, t)) {
                        std::string j = temperatureJson(t);
                        std::lock_guard<std::mutex> lk(cam.m);
                        cam.temperature = j;
                    }
                }
              } catch(ob::Error &e) {
                close(cam, L, kOpening, std::string("SDK error while streaming: ") + E_MSG(e) + ": reopening");
              } catch(std::exception &e) {
                close(cam, L, kOpening, std::string("error while streaming: ") + e.what() + ": reopening");
              }
                continue;
            }
            try {
                if(!list) list = ctx.queryDeviceList();
                uint32_t idx = UINT32_MAX;
                for(uint32_t k = 0; k < DL_COUNT(list); ++k)
                    if(std::string(DL_SERIAL(list, k)) == cam.serial) idx = k;
                if(idx == UINT32_MAX) {
                    if(cam.state != kMissing || L.lastWhy != "not on the USB bus") {
                        std::cerr << "[" << cam.label << "] missing: not on the USB bus" << std::endl;
                        L.lastWhy = "not on the USB bus";
                        cam.setState(kMissing, L.lastWhy);
                    }
                    continue;
                }
                if(open(cam, L, list, idx)) {
                    L.open       = true;
                    L.openedMono = monoNs();
                    L.lastWhy.clear();
                    {
                        std::string port = usbPortOf(cam.serial);
                        std::lock_guard<std::mutex> lk(cam.m);
                        cam.usbPort = port;
                    }
                    std::cerr << "[" << cam.label << "] opened (port " << cam.usbPort << "), depth " << cam.profDepth << ", colour " << cam.profColor
                              << (cam.rateNote.empty() ? std::string() : " -- " + cam.rateNote) << std::endl;
                    list = nullptr;
                }
            } catch(ob::Error &e) {
                close(cam, L, kBusy, std::string("SDK: ") + E_MSG(e));
                list = nullptr;
            } catch(std::exception &e) {
                close(cam, L, kOpening, std::string("error: ") + e.what());
                list = nullptr;
            }
        }
    }
}

void SdkSource::closeAll() {
    for(size_t i = 0; i < cams_.size(); ++i)
        if(slots_[i].c) close(*cams_[i], slots_[i], kOpening, "the service is stopping");
}
#endif  // FEMTOD_NO_SDK

// ---- the service's entry point ---------------------------------------------------------------------------------------
int serveUsage(const std::string &why);

// --motion-golden FILE: the motion check's functions (motionScore, lagPartner, stillRun: the ones the ring and selectPre
// use) on frames from a file, printed as JSON, for tests/test_femtod.py to compare with robot/femto/motion_check.py's
// golden. FILE, whitespace-separated: W H N FPS LAG_S T_MEAN T_FRAC PIXEL_MM; N stamps in us; P and P pairs a b; then
// N frames of W*H depth values, row-major.
int motionGolden(const char *path) {
    std::ifstream f(path);
    int      w = 0, h = 0, n = 0, np = 0;
    double   fps = 0, lag = 0, tMean = 0, tFrac = 0, pixel = 0;
    if(!(f >> w >> h >> n >> fps >> lag >> tMean >> tFrac >> pixel) || w <= 0 || h <= 0 || n <= 0 || fps <= 0)
        return serveUsage(std::string("--motion-golden: cannot read the header of ") + path);
    std::vector<int64_t> ts(size_t(n), 0);
    for(auto &t: ts) f >> t;
    f >> np;
    std::vector<std::pair<int, int>> pairs(size_t(std::max(0, np)));
    for(auto &pr: pairs) f >> pr.first >> pr.second;
    std::vector<std::vector<uint16_t>> fr(size_t(n), std::vector<uint16_t>(size_t(w) * size_t(h)));
    for(auto &v: fr)
        for(auto &x: v) { unsigned u = 0; f >> u; x = uint16_t(u); }
    if(!f) return serveUsage(std::string("--motion-golden: ") + path + " ends early");
    auto score = [&](int a, int b, std::ostream &o) {
        double   mean = -1, changed = -1;
        uint64_t kept = 0;
        bool     ok   = motionScore(fr[size_t(a)].data(), fr[size_t(b)].data(), w, h, pixel, mean, changed, &kept);
        o << "\"mean_mm\":" << (ok ? fmtD(mean, 17) : "null") << ",\"changed_frac\":" << (ok ? fmtD(changed, 17) : "null") << ",\"n\":" << kept;
        return ok && !(mean > tMean || changed > tFrac);
    };
    std::vector<int64_t> partner(static_cast<size_t>(n));
    std::vector<char>    moves(static_cast<size_t>(n));
    std::ostringstream   o;
    o << "{\"series\":[";
    for(int i = 0; i < n; ++i) {
        partner[size_t(i)] = lagPartner(i, 0, [&](int64_t k) { return ts[size_t(k)]; }, fps, lag, 4 * std::max(1, int(std::lround(lag * fps))) + 4);
        o << (i ? "," : "") << "{\"i\":" << i << ",\"partner\":";
        if(partner[size_t(i)] < 0) {
            o << "null,\"mean_mm\":null,\"changed_frac\":null,\"n\":0}";
            moves[size_t(i)] = 1;
            continue;
        }
        o << partner[size_t(i)] << ",";
        moves[size_t(i)] = !score(i, int(partner[size_t(i)]), o);
        o << "}";
    }
    o << "],\"pairs\":[";
    for(size_t k = 0; k < pairs.size(); ++k) {
        o << (k ? "," : "") << "{\"a\":" << pairs[k].first << ",\"b\":" << pairs[k].second << ",";
        score(pairs[k].first, pairs[k].second, o);
        o << "}";
    }
    o << "],\"moves\":[";
    for(int i = 0; i < n; ++i) o << (i ? "," : "") << (moves[size_t(i)] ? "true" : "false");
    o << "],\"still_run_start\":{";
    std::vector<int64_t> picks;
    std::ostringstream   sink;
    for(int e = 0; e < n; ++e) {
        stillRun(0, e, 1, INT_MAX, [&](int64_t k) { return moves[size_t(k)] != 0; }, [](int64_t) { return true; },
                 [&](int64_t a, int64_t b) { return score(int(a), int(b), sink); }, picks);
        o << (e ? "," : "") << "\"" << e << "\":" << (picks.empty() ? std::string("null") : std::to_string(picks.back()));
    }
    o << "}}";
    std::cout << o.str() << std::endl;
    return 0;
}

int serveUsage(const std::string &why) {
    std::cerr << "femtod: " << why << "\nusage: femto_record --serve [--config F] [--run-dir D] [--replay <femto-record folder> [--replay-fps R | --replay-pace recorded [--replay-lead S]]]"
              << std::endl;
    return 2;
}

// The arguments after argv[i] as numbers, for the hidden options; false with a message when
// one is none, or there are not `want` (0: W, H and W * H more).
bool numbers(int argc, char **argv, int i, size_t want, const char *usage, std::vector<uint64_t> &v) {
    v.clear();
    for(int k = i + 1; k < argc; ++k) {
        char *end = nullptr;
        v.push_back(strtoull(argv[k], &end, 0));
        if(!end || *end || !argv[k][0]) { serveUsage(std::string(argv[i]) + ": not a number: " + argv[k]); return false; }
    }
    if(want ? v.size() == want : v.size() >= 2 && v[0] * v[1] == v.size() - 2) return true;
    serveUsage(usage);
    return false;
}
int printHex(const uint8_t *p, size_t n) {
    for(size_t k = 0; k < n; ++k) printf("%s%02x", k ? " " : "", p[k]);
    printf("\n");
    return 0;
}

// --tap-header FLAGS W H SEQ CAPTURE_NS LEN: prints the tap header as hex and exits (the tests pin it, protocol section 3).
int printTapHeader(int argc, char **argv, int i) {
    std::vector<uint64_t> v;
    if(!numbers(argc, argv, i, 6, "--tap-header FLAGS W H SEQ CAPTURE_NS LEN", v)) return 2;
    uint8_t h[32];
    tapHeader(h, uint16_t(v[0]), uint16_t(v[1]), uint16_t(v[2]), uint32_t(v[3]), v[4], uint32_t(v[5]));
    return printHex(h, sizeof h);
}

// The same for the depth tap's header and packing (protocol section 9).
int printDepthHeader(int argc, char **argv, int i) {
    std::vector<uint64_t> v;
    if(!numbers(argc, argv, i, 13, "--depth-header SEQ UNIT_UM DW DH CW CH DEPTH_NS COLOR_NS RECEIVED_NS ASKED_NS SENT_NS DEPTH_LEN COLOR_LEN", v)) return 2;
    DepthHeader h;
    h.seq = uint32_t(v[0]); h.unitUm = uint32_t(v[1]);
    h.dw = uint16_t(v[2]); h.dh = uint16_t(v[3]); h.cw = uint16_t(v[4]); h.ch = uint16_t(v[5]);
    h.depthNs = int64_t(v[6]); h.colorNs = int64_t(v[7]); h.receivedNs = int64_t(v[8]); h.askedNs = int64_t(v[9]); h.sentNs = int64_t(v[10]);
    h.depthLen = uint32_t(v[11]); h.colorLen = uint32_t(v[12]);
    uint8_t o[kDepthHeader];
    depthHeader(o, h);
    return printHex(o, sizeof o);
}
int printRvl(int argc, char **argv, int i) {
    std::vector<uint64_t> v;
    if(!numbers(argc, argv, i, 0, "--rvl W H V V ... (W * H values)", v)) return 2;
    std::vector<uint16_t> px(v.begin() + 2, v.end());
    std::vector<uint8_t>  o(rvlMax(px.size()));
    return printHex(o.data(), rvlPack(px.data(), px.size(), o.data()));
}

int serveMain(int argc, char **argv) {
    std::string configPath = "/home/jetson/femto/femtod.conf", runDir = "/run/teleop-femtod", replay;
    bool        configGiven = false;
    bool        recorded    = false;  // --replay-pace
    double      replayFps   = 0, replayLead = 2;
    for(int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        auto        val = [&](std::string &out) {
            if(i + 1 >= argc) return false;
            out = argv[++i];
            return true;
        };
        std::string v;
        if(k == "--serve") continue;
        if(k == "--tap-header") return printTapHeader(argc, argv, i);
        if(k == "--depth-header") return printDepthHeader(argc, argv, i);
        if(k == "--rvl") return printRvl(argc, argv, i);
        if(k == "--motion-golden") return i + 1 < argc ? motionGolden(argv[i + 1]) : serveUsage("--motion-golden FILE");
        if(k == "--config") { if(!val(configPath)) return serveUsage("--config needs a file"); configGiven = true; }
        else if(k == "--run-dir") { if(!val(runDir)) return serveUsage("--run-dir needs a directory"); }
        else if(k == "--replay") { if(!val(replay)) return serveUsage("--replay needs a folder"); }
        else if(k == "--replay-fps") { if(!val(v) || !toDouble(v, replayFps) || !(replayFps > 0 && replayFps <= 120)) return serveUsage("--replay-fps is in (0, 120]"); }
        else if(k == "--replay-pace") { if(!val(v) || v != "recorded") return serveUsage("--replay-pace is recorded"); recorded = true; }
        else if(k == "--replay-lead") { if(!val(v) || !toDouble(v, replayLead) || !(replayLead >= 0 && replayLead <= 3600)) return serveUsage("--replay-lead is in [0, 3600] s"); }
        else return serveUsage("unknown option " + k);
    }
    if(recorded && (replay.empty() || replayFps > 0)) return serveUsage("--replay-pace recorded goes with --replay, without --replay-fps");
#ifdef FEMTOD_NO_SDK
    if(replay.empty()) return serveUsage("this build has no Orbbec SDK (-DFEMTOD_NO_SDK): --replay is required");
#endif
    Config cfg;
    std::string err;
    if(!loadConfig(configPath, configGiven, cfg, err)) { std::cerr << "femtod: bad config: " << err << std::endl; return 2; }
    if(replayFps <= 0) replayFps = cfg.depthFps;

    // The run directory: systemd's RuntimeDirectory, or a test's.
    struct stat sb;
    if(stat(runDir.c_str(), &sb) != 0) mkdir(runDir.c_str(), 0755);
    if(stat(runDir.c_str(), &sb) != 0 || !S_ISDIR(sb.st_mode) || access(runDir.c_str(), W_OK | X_OK) != 0) {
        std::cerr << "femtod: cannot use the run directory " << runDir << ": " << strerror(errno) << std::endl;
        return 3;
    }
    // Who owns what the service writes when it runs as root (protocol section 1: sockets group jetson; recordings the user's).
    if(struct passwd *pw = getpwnam(cfg.user.c_str())) {
        g_ownUid = pw->pw_uid;
        g_ownGid = pw->pw_gid;
    } else if(geteuid() == 0) {
        std::cerr << "femtod: user '" << cfg.user << "' not found: recordings and sockets stay root's" << std::endl;
    }

    g_wakeFd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if(g_wakeFd < 0) { std::cerr << "femtod: eventfd: " << strerror(errno) << std::endl; return 1; }
    struct sigaction sa{};
    sa.sa_handler = onSignal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
    signal(SIGPIPE, SIG_IGN);

    // The cameras: the config's labels, or the replayed folder's camera folders.
    std::vector<std::unique_ptr<Camera>>   cams;
    std::vector<std::unique_ptr<ReplayCam>> rcs;  // per camera, null when it is not in the replayed folder
    auto addCam = [&](const std::string &label, const std::string &serial) {
        std::unique_ptr<Camera> c(new Camera);
        c->label  = label;
        c->serial = serial;
        c->cfg    = &cfg;
        cams.push_back(std::move(c));
    };
    std::vector<std::string> replayDirs;
    if(!replay.empty()) {
        DIR *d = opendir(replay.c_str());
        if(!d) { std::cerr << "femtod: --replay " << replay << ": " << strerror(errno) << std::endl; return 2; }
        while(dirent *e = readdir(d)) {
            std::string n = e->d_name;
            if(n[0] == '.') continue;
            struct stat s2;
            if(stat((replay + "/" + n + "/index_depth.csv").c_str(), &s2) == 0) replayDirs.push_back(n);
        }
        closedir(d);
        std::sort(replayDirs.begin(), replayDirs.end());
        if(replayDirs.empty()) { std::cerr << "femtod: --replay " << replay << ": no camera folder with an index_depth.csv" << std::endl; return 2; }
    }
    for(auto &kv: cfg.labels) addCam(kv.second, kv.first);
    for(auto &n: replayDirs) {  // a replayed camera the config does not name serves under its folder's name
        bool known = false;
        for(auto &c: cams) known = known || c->label == n;
        if(!known && safeLabel(n)) addCam(n, "");
    }
    for(auto &c: cams)
        if(!safeLabel(c->label)) { std::cerr << "femtod: bad config: label '" << c->label << "' (letters, digits, - and _)" << std::endl; return 2; }

    Server server(cfg, cams, runDir);
    if(!server.bindAll(err)) {
        std::cerr << "femtod: " << err << std::endl;
        server.shutdown();
        return 3;
    }
    std::cerr << kVersion << " pid " << getpid() << " serving on " << runDir << "/control.sock; config " << configJson(cfg) << std::endl;
    if(cfg.ringCap() < size_t(Config::kStillRing))
        std::cerr << "note: ring_s " << fmtD(cfg.ringSEff()) << " holds " << cfg.ringCap() << " depth frames at " << cfg.depthFps << " fps, under the "
                  << Config::kStillRing << " a 70-frame still needs from the ring (ring_s = auto holds them)" << std::endl;

    std::vector<std::thread> sources;
    if(!replay.empty()) {
        rcs.resize(cams.size());
        for(size_t i = 0; i < cams.size(); ++i) {
            Camera &cam = *cams[i];
            std::unique_ptr<ReplayCam> rc(new ReplayCam);
            std::string folder;
            // A camera folder is matched by its calibration.json's serial, else by its name.
            for(auto &n: replayDirs) {
                std::vector<uint8_t> cal;
                std::string calib;
                if(readFile(replay + "/" + n + "/calibration.json", cal)) calib.assign(cal.begin(), cal.end());
                if(!cam.serial.empty() && calib.find("\"" + cam.serial + "\"") != std::string::npos) { folder = n; break; }
            }
            if(folder.empty())
                for(auto &n: replayDirs)
                    if(n == cam.label) folder = n;
            if(folder.empty()) {
                cam.setState(kMissing, "not in the replayed folder");
                continue;
            }
            if(!loadReplayCam(replay + "/" + folder, *rc, err)) {
                std::cerr << "femtod: --replay: " << err << std::endl;
                cam.setState(kMissing, "replay: " + err);
                continue;
            }
            if(recorded && rc->rows[0].m.mono <= 0) {
                cam.setState(kMissing, "replay: a picture without host_mono_ns: it cannot be played as it was recorded");
                continue;
            }
            if(cam.serial.empty()) cam.serial = rc->serial;
            cam.calibration = rc->calib;
            cam.profDepth   = std::to_string(rc->dw) + "x" + std::to_string(rc->dh) + "@" + (recorded ? "recorded" : fmtD(replayFps, 4)) + " Y16 (replay)";
            cam.profColor   = rc->color.empty() ? "off" : std::to_string(rc->cw) + "x" + std::to_string(rc->ch) + "@" + (recorded ? "recorded" : std::to_string(cfg.colorFps)) + " MJPG (replay)";
            cam.profIr      = rc->ir.empty() ? "off" : std::to_string(rc->iw) + "x" + std::to_string(rc->ih) + " Y16 (replay)";
            cam.usbPort     = "replay";
            cam.allocate(rc->dw, rc->dh, cfg.colorFps);
            std::cerr << "[" << cam.label << "] replaying " << replay << "/" << folder << ": " << rc->depth.size() << " depth, " << rc->color.size() << " colour, "
                      << rc->ir.size() << " IR frames, ";
            if(recorded) std::cerr << "as recorded" << std::endl;
            else std::cerr << "depth at " << replayFps << " fps, colour at " << cfg.colorFps << " fps" << std::endl;
            rcs[i] = std::move(rc);
            if(recorded) continue;  // started below, when every camera is loaded
            ReplayCam *rp = rcs[i].get();
            int colorFps = cfg.colorFps;
            sources.emplace_back([&cam, rp, replayFps, colorFps]() { replayRun(cam, *rp, replayFps, colorFps); });
        }
        if(recorded) {  // one shift for all cameras: the recording's first arrival comes at the start
            int64_t first = INT64_MAX;
            for(auto &rc: rcs)
                if(rc) first = std::min(first, rc->rows[0].m.mono);
            int64_t shift = monoNs() + int64_t(replayLead * 1e9) - first;
            if(first != INT64_MAX) server.replayShift = std::to_string(shift);
            for(size_t i = 0; i < cams.size(); ++i) {
                if(!rcs[i]) continue;
                Camera    &cam = *cams[i];
                ReplayCam *rp  = rcs[i].get();
                sources.emplace_back([&cam, rp, shift]() { replayRecorded(cam, *rp, shift); });
            }
        }
    } else {
#ifndef FEMTOD_NO_SDK
        sources.emplace_back([&cfg, &cams]() {
            std::string why;
            try {
                SdkSource src(cfg, cams);
                src.run();
            } catch(ob::Error &e) {
                why = std::string("the SDK failed: ") + E_MSG(e);
            } catch(std::exception &e) {
                why = std::string("the camera manager failed: ") + e.what();
            } catch(...) {
                why = "the camera manager failed: an unknown exception";
            }
            // run() returns only once g_stop is set. Any other end leaves nothing opening the cameras while status still
            // answers, so systemd would never restart it and CameraHost never fall back: the service exits non-zero
            // instead (Restart=on-failure; StartLimitBurst gives the cameras to V4L2 if it keeps failing).
            if(!g_stop) {
                if(why.empty()) why = "the camera manager ended";
                std::cerr << "femtod: " << why << ": exiting (status 1) for systemd to restart it" << std::endl;
                for(auto &c: cams) c->setState(kOpening, why);
                g_sourceFailed = true;
                g_stop         = true;
                wakeIo();
            }
        });
#endif
    }

    server.loop();

    std::cerr << "femtod: stopping" << std::endl;
    {
        std::lock_guard<std::mutex> lk(g_jobM);
        if(g_job) g_job->stopReq = true;
    }
    for(auto &c: cams) c->cv.notify_all();
    if(g_jobThread.joinable()) g_jobThread.join();
    server.deliverFinal(2000000000LL);
    for(auto &t: sources) t.join();
    server.shutdown();
    close(g_wakeFd);
    return g_sourceFailed ? 1 : 0;
}

}  // namespace femtod

// The counting allocator behind femtod::g_frameAllocs: malloc, as libstdc++'s own operator new, plus one thread-local
// test. The aligned and array forms keep their library definitions (the array forms call these).
// Out of line: inlined into libstdc++'s allocators, GCC 13 pairs the free() with the new-expression and warns
// (-Wmismatched-new-delete), though this new is malloc.
__attribute__((noinline)) void *operator new(size_t n) {
    if(femtod::t_countAllocs) femtod::g_frameAllocs.fetch_add(1, std::memory_order_relaxed);
    for(;;) {
        if(void *p = std::malloc(n ? n : 1)) return p;
        std::new_handler h = std::get_new_handler();
        if(!h) throw std::bad_alloc();
        h();
    }
}
__attribute__((noinline)) void operator delete(void *p) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete(void *p, size_t) noexcept { std::free(p); }

int main(int argc, char **argv) {
    for(int i = 1; i < argc; ++i)
        for(const char *k: {"--serve", "--tap-header", "--depth-header", "--rvl", "--motion-golden"})
            if(std::string(argv[i]) == k) return femtod::serveMain(argc, argv);
#ifdef FEMTOD_NO_SDK
    std::cerr << "this build has no Orbbec SDK (-DFEMTOD_NO_SDK): only --serve --replay" << std::endl;
    return 2;
#else
    return recordMain(argc, argv);
#endif
}
