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

#include <libobsensor/ObSensor.hpp>
#include <png.h>

// One source for both Orbbec SDK generations. SDK v2 needs Femto Bolt firmware >= 1.1.2; with
// older firmware (ours shipped 1.0.9) v2 fails with "Failed to get NVRAM data, timeout!", so the
// recorder is built against SDK v1 (1.10.x, Femto Bolt firmware >= 1.0.6) with -DOB_SDK_V1. SDK v1
// is also the one that still opens the DaBai DCW (an OpenNI-protocol device; v2 dropped those).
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

#include <algorithm>
#include <atomic>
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
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <thread>
#include <vector>

namespace {

int64_t clockNs(clockid_t id) {
    timespec ts{};
    clock_gettime(id, &ts);
    return int64_t(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

void mkdirs(const std::string &p) {
    std::string acc;
    std::stringstream ss(p);
    std::string part;
    if(!p.empty() && p[0] == '/') acc = "/";
    while(std::getline(ss, part, '/')) {
        if(part.empty()) continue;
        acc += part + "/";
        mkdir(acc.c_str(), 0755);
    }
}

bool writePng16(const std::string &path, const uint8_t *data, int w, int h) {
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
    png_set_compression_level(png, 1);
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

struct Job {
    std::string          path;
    std::vector<uint8_t> data;
    int                  w = 0, h = 0;
    bool                 png16 = false;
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
            bool ok = j.png16 ? writePng16(j.path, j.data.data(), j.w, j.h) : writeRaw(j.path, j.data.data(), j.data.size());
            if(!ok) {
                failures_++;
                std::cerr << "write failed: " << j.path << std::endl;
            }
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
};

std::string jsonEsc(const std::string &s) {
    std::string o;
    for(char c: s) {
        if(c == '"' || c == '\\') o += '\\';
        o += c;
    }
    return o;
}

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

double freeGb(const std::string &path) {
    struct statvfs v {};
    if(statvfs(path.c_str(), &v) != 0) return -1;
    return double(v.f_bavail) * double(v.f_frsize) / 1e9;
}

bool parseSize(const std::string &s, int &w, int &h) { return sscanf(s.c_str(), "%dx%d", &w, &h) == 2 && w > 0 && h > 0; }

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

void writeCalibration(Cam &c, const Args &a) {
    std::ofstream o(c.dir + "/calibration.json");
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

// Chooses and enables one camera's streams. False, with the reason printed and what the sensor offers, when a stream
// cannot be had as asked: nothing starts then, so no camera records with settings nobody chose.
bool configure(Cam &c, const Args &a) {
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
        col.w = a.colorW; col.h = a.colorH; col.fps = a.fps; col.formats = {OB_FORMAT_MJPG};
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
        std::cerr << "[" << c.label << "] no depth profile " << (d.w ? std::to_string(d.w) + "x" + std::to_string(d.h) : std::string("(auto)")) << " at " << d.fps
                  << " fps; the depth sensor offers: " << listStr(depthPs) << std::endl;
        return false;
    }
    c.how["depth"] = how;
    bool wantColor = c.mode || a.otherColor != "none";
    if(wantColor) {
        c.pColor = pickProfile(colorPs, col, how);
        if(!c.pColor) {
            std::cerr << "[" << c.label << "] no colour profile " << (col.w ? std::to_string(col.w) + "x" + std::to_string(col.h) : std::string("(auto)")) << " at " << col.fps
                      << " fps; the colour sensor offers: " << listStr(colorPs) << " (--dabai-color none records without colour)" << std::endl;
            return false;
        }
        c.how["color"] = how;
    }
    if(c.irEvery > 0) {
        ir.w = int(P_W(c.pDepth)); ir.h = int(P_H(c.pDepth)); ir.fps = int(P_FPS(c.pDepth)); ir.formats = {OB_FORMAT_Y16, OB_FORMAT_Y8};
        c.pIr = pickProfile(irPs, ir, how);
        if(!c.pIr) {
            std::cerr << "[" << c.label << "] no IR profile " << ir.w << "x" << ir.h << " at " << ir.fps << " fps beside depth; the IR sensor offers: " << listStr(irPs)
                      << (c.mode ? " (--ir-every 0 records without IR)" : " (--dabai-ir-every 0 records without IR)") << std::endl;
            return false;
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

}  // namespace

int main(int argc, char **argv) {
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
            auto dev  = list->getDevice(i);
            auto info = dev->getDeviceInfo();
            std::unique_ptr<Cam> c(new Cam);
            c->dev    = dev;
            c->serial = I_SERIAL(info);
            c->uid    = I_UID(info);
            c->fw     = I_FW(info);
            c->conn   = I_CONN(info);
            c->name   = I_NAME(info);
            c->label  = labels.count(c->serial) ? labels[c->serial] : c->serial;
            try { c->pid = I_PID(info); } catch(ob::Error &) {}
            // A Femto Bolt records in the chosen depth mode; any other camera (the DaBai DCW) in the profiles it offers.
            bool femto = c->name.find("Femto") != std::string::npos;
            c->kind    = femto ? "femto-bolt" : (c->name.find("DaBai") != std::string::npos ? "dabai" : "orbbec");
            c->mode    = femto ? femtoMode : nullptr;

            std::cout << "device " << i << ": " << c->name << " serial=" << c->serial << " label=" << c->label << " kind=" << c->kind << " fw=" << c->fw << " conn=" << c->conn
                      << " uid=" << c->uid << " pid=0x" << std::hex << c->pid << std::dec << std::endl;
            // Power: the Femto Bolt's depth module needs more than a USB 3 port's 0.9 A. With too
            // little power the colour camera still streams but the depth module's NVRAM reads as
            // zeros and the depth engine cannot start (retCode 103 / "Failed to get NVRAM data").
            if(femto) {
                try {
                    c->usbPower = dev->getIntProperty(OB_PROP_USB_POWER_STATE_INT);
                    std::cout << "  usb power state: " << c->usbPower << " (0 none, 1 5V/0.9A, 2 5V/1.5A, 3 5V/3A)" << std::endl;
                } catch(ob::Error &e) { std::cerr << "  usb power state: " << E_MSG(e) << std::endl; }
                try {
                    c->dcPower = dev->getIntProperty(OB_PROP_DC_POWER_STATE_INT);
                    std::cout << "  dc power state: " << c->dcPower << " (0 none, 1 plugged)" << std::endl;
                } catch(ob::Error &e) { std::cerr << "  dc power state: " << E_MSG(e) << std::endl; }
            }
            // The camera's sync role: --sync-roles by label, else --sync; --sync, --trigger-out and bare delays are
            // for the Femto Bolts, a label names any camera (docs/adr/0040 amendment 2).
            std::string role = perLabel(a.syncRoles, c->label);
            std::string dd = perLabel(a.depthDelays, c->label), cd = perLabel(a.colorDelays, c->label);
            if(!femto) {
                if(a.depthDelays.find('=') == std::string::npos) dd.clear();
                if(a.colorDelays.find('=') == std::string::npos) cd.clear();
            }
            if(role.empty() && femto) role = a.syncMode;
            if(role.empty()) role = "keep";
            bool askedSync = role != "keep" || !dd.empty() || !cd.empty() || (femto && a.triggerOut != "keep");
            try {
                auto sc          = dev->getMultiDeviceSyncConfig();
                c->syncBeforeCfg = sc;
                c->syncBefore    = syncJson(sc);
                std::cout << "  sync config: " << c->syncBefore << " supported bitmap=0x" << std::hex << dev->getSupportedMultiDeviceSyncModeBitmap() << std::dec
                          << std::endl;
                OBMultiDeviceSyncMode m;
                if(role != "keep" && parseSyncMode(role, m)) { sc.syncMode = m; c->syncRole = role; }
                if(!dd.empty()) sc.depthDelayUs = std::stoi(dd);
                if(!cd.empty()) sc.colorDelayUs = std::stoi(cd);
                if(femto && a.triggerOut != "keep") sc.triggerOutEnable = a.triggerOut == "on";
                c->syncAfter = syncJson(sc);
                if(askedSync && c->syncAfter != c->syncBefore && !a.probeOnly && !a.syncReset) {
                    dev->setMultiDeviceSyncConfig(sc);
                    c->syncChanged = true;
                    c->syncAfter   = syncJson(dev->getMultiDeviceSyncConfig());  // what the device took
                    std::cout << "  sync config set: " << c->syncAfter << std::endl;
                }
            } catch(ob::Error &e) {
                std::cerr << "  sync config: " << E_MSG(e) << std::endl;
                if(askedSync && !a.probeOnly && !a.syncReset) {
                    std::cerr << "refusing to record: [" << c->label << "] the sync configuration asked for could not be set" << std::endl;
                    return 9;
                }
            }
            try {
                c->globalTs = dev->isGlobalTimestampSupported();
#ifndef OB_SDK_V1
                if(c->globalTs && !a.probeOnly) dev->enableGlobalTimestamp(true);
#endif
                std::cout << "  global timestamp supported: " << c->globalTs << std::endl;
            } catch(ob::Error &e) {
                std::cerr << "  global timestamp: " << E_MSG(e) << std::endl;
            }
            c->props = readProps(dev);
            std::cout << "  properties: " << c->props << std::endl;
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
