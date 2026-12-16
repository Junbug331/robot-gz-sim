#include "../orgo_lift/OrgoDeckController.h"
#include "../orgo_lift/OrgoDeckLoadEstimator.h"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>
#include <spdlog/sinks/ringbuffer_sink.h>

#include <algorithm>
#include <array>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace
{
using Bytes = std::array<uint8_t, 8>;

class DeckLogCapture
{
public:
    DeckLogCapture()
    {
        auto logger = spdlog::default_logger();
        old_level_  = logger->level();
        logger->set_level(spdlog::level::info);
        logger->sinks().push_back(sink_);
    }

    ~DeckLogCapture()
    {
        auto logger = spdlog::default_logger();
        auto &sinks = logger->sinks();
        sinks.erase(std::remove(sinks.begin(), sinks.end(), sink_), sinks.end());
        logger->set_level(old_level_);
    }

    std::string text() const
    {
        std::string out;
        for (const auto &line : sink_->last_formatted()) out += line;
        return out;
    }

private:
    std::shared_ptr<spdlog::sinks::ringbuffer_sink_mt> sink_ =
        std::make_shared<spdlog::sinks::ringbuffer_sink_mt>(256);
    spdlog::level::level_enum old_level_ = spdlog::level::info;
};

uint8_t hexNibble(char c)
{
    if (c >= '0' && c <= '9') return static_cast<uint8_t>(c - '0');
    if (c >= 'a' && c <= 'f') return static_cast<uint8_t>(10 + (c - 'a'));
    if (c >= 'A' && c <= 'F') return static_cast<uint8_t>(10 + (c - 'A'));
    throw std::runtime_error("invalid hex digit in ORGO-30 golden fixture");
}

Bytes decodeHex8(const std::string &hex)
{
    if (hex.size() != 16u) throw std::runtime_error("expected 16 hex chars, got: " + hex);
    Bytes out{};
    for (std::size_t i = 0; i < 8u; ++i)
    {
        const uint8_t hi = hexNibble(hex[2u * i]);
        const uint8_t lo = hexNibble(hex[2u * i + 1u]);
        out[i]           = static_cast<uint8_t>((hi << 4u) | lo);
    }
    return out;
}

std::string encodeHex8(const uint8_t data[8])
{
    std::ostringstream os;
    os << std::hex << std::setfill('0');
    for (std::size_t i = 0; i < 8u; ++i) os << std::setw(2) << static_cast<unsigned int>(data[i]);
    return os.str();
}

struct TranscriptStep
{
    std::string step;
    std::string advance_before;
    std::string request;
    std::string reply;
    std::string advance_after;
    std::string motion;
};

struct OrgoGoldenFixture
{
    std::map<std::string, Bytes> requests;
    std::map<std::string, Bytes> replies;
    std::vector<TranscriptStep>  transcript;
};

std::string extractJsonSection(const std::string &content, const std::string &key)
{
    const std::string needle = "\"" + key + "\"";
    const std::size_t kpos   = content.find(needle);
    if (kpos == std::string::npos) throw std::runtime_error("missing JSON section: " + key);
    const std::size_t open = content.find('[', kpos);
    if (open == std::string::npos) throw std::runtime_error("missing '[' for section: " + key);
    int         depth = 0;
    std::size_t i     = open;
    for (; i < content.size(); ++i)
    {
        if (content[i] == '[') ++depth;
        else if (content[i] == ']')
        {
            --depth;
            if (depth == 0) return content.substr(open, i - open + 1u);
        }
    }
    throw std::runtime_error("unterminated JSON section: " + key);
}

std::string readField(const std::string &obj, const std::string &key)
{
    const std::regex re("\"" + key + "\"\\s*:\\s*\"([^\"]+)\"");
    std::smatch      m;
    if (!std::regex_search(obj, m, re)) return {};
    return m[1].str();
}

const OrgoGoldenFixture &loadFixture()
{
    static const OrgoGoldenFixture kFixture = []() {
        std::vector<std::string> candidates;
        if (const char *env = std::getenv("ORGO30_GOLDEN_FRAMES_JSON"); env && *env)
        {
            candidates.emplace_back(env);
        }
#ifdef ORGO30_GOLDEN_FRAMES_JSON
        candidates.emplace_back(ORGO30_GOLDEN_FRAMES_JSON);
#endif
        std::string content;
        std::string opened;
        for (const std::string &path : candidates)
        {
            std::ifstream in(path);
            if (!in.is_open()) continue;
            std::ostringstream ss;
            ss << in.rdbuf();
            content = ss.str();
            opened  = path;
            break;
        }
        if (opened.empty())
        {
            throw std::runtime_error("cannot locate orgo30_golden_frames.json (set ORGO30_GOLDEN_FRAMES_JSON)");
        }
        if (content.find("\"ORGO30_CAN\"") == std::string::npos)
        {
            throw std::runtime_error("unexpected protocol header in " + opened);
        }

        OrgoGoldenFixture fx;
        const std::regex  obj_re("\\{[^{}]+\\}");
        auto parseNamedHex = [&](const std::string &section, std::map<std::string, Bytes> &dst) {
            const std::string body = extractJsonSection(content, section);
            for (auto it = std::sregex_iterator(body.begin(), body.end(), obj_re); it != std::sregex_iterator(); ++it)
            {
                const std::string obj  = it->str();
                const std::string name = readField(obj, "name");
                const std::string hex  = readField(obj, "hex");
                if (name.empty() || hex.empty()) throw std::runtime_error("malformed entry in " + section);
                dst[name] = decodeHex8(hex);
            }
        };
        parseNamedHex("requests", fx.requests);
        parseNamedHex("replies", fx.replies);

        const std::string t_body = extractJsonSection(content, "transcript");
        for (auto it = std::sregex_iterator(t_body.begin(), t_body.end(), obj_re); it != std::sregex_iterator(); ++it)
        {
            const std::string obj = it->str();
            TranscriptStep    s;
            s.step           = readField(obj, "step");
            s.advance_before = readField(obj, "advance_before");
            s.request        = readField(obj, "request");
            s.reply          = readField(obj, "reply");
            s.advance_after  = readField(obj, "advance_after");
            s.motion         = readField(obj, "motion");
            if (s.step.empty() || s.request.empty() || s.reply.empty() || s.motion.empty())
            {
                throw std::runtime_error("malformed transcript entry in " + opened);
            }
            fx.transcript.push_back(std::move(s));
        }
        if (fx.requests.size() != 14u || fx.transcript.empty())
        {
            throw std::runtime_error("incomplete ORGO-30 golden fixture: " + opened);
        }
        return fx;
    }();
    return kFixture;
}

can_frame makeRequest(const Bytes &data)
{
    can_frame frame{};
    frame.can_id  = 0x607;
    frame.can_dlc = 8;
    std::copy(data.begin(), data.end(), frame.data);
    return frame;
}

TEST(OrgoDeck, GoldenTranscriptAndRejectionsMatchProtocolFixture)
{
    const auto    &fx = loadFixture();
    DeckLogCapture logs;
    gazebo_sim::OrgoDeckController deck(1);

    auto exchange = [&](const Bytes &command, const Bytes &expected, const std::string &label) {
        const auto response = deck.handle(makeRequest(command), 0.0);
        EXPECT_TRUE(response.has_value()) << label;
        if (!response) return;
        EXPECT_EQ(response->can_id, 0x587u) << label;
        EXPECT_EQ(response->can_dlc, 8) << label;
        EXPECT_EQ(encodeHex8(response->data), encodeHex8(expected.data())) << label;
    };

    // Position clamping at negative joint reading and idle current query.
    {
        const auto neg_pos = deck.handle(makeRequest(fx.requests.at("query_position")), -0.000025);
        ASSERT_TRUE(neg_pos.has_value());
        EXPECT_EQ(encodeHex8(neg_pos->data), encodeHex8(fx.replies.at("position_neg3").data()));
        exchange(fx.requests.at("query_current"), fx.replies.at("current_idle"), "idle_current");
    }

    double height_m = 0.012;
    auto   advance  = [&](const std::string &where, const std::string &step_name) {
        if (where.empty()) return;
        if (where == "middle")
        {
            height_m = 0.050;
            EXPECT_GT(deck.velocity(height_m, 0.001), 0.0) << step_name;
        }
        else if (where == "top")
        {
            height_m = 0.100;
            EXPECT_LT(deck.velocity(height_m, 0.001), 0.0) << step_name << " origin returns DOWN";
        }
        else if (where == "bottom")
        {
            height_m = 0.0;
            EXPECT_EQ(deck.velocity(height_m, 0.001), 0.0) << step_name << " stops at bottom";
        }
        else if (where == "travel")
        {
            height_m           = 0.001175;
            const auto pos_rsp = deck.handle(makeRequest(fx.requests.at("query_position")), height_m);
            ASSERT_TRUE(pos_rsp.has_value());
            EXPECT_EQ(encodeHex8(pos_rsp->data), encodeHex8(fx.replies.at("position_141").data()));
            height_m = 0.020;
        }
        else if (where == "braked")
        {
            height_m                   += 0.0015;
            const double braking_speed  = deck.velocity(height_m, 0.001);
            EXPECT_GT(braking_speed, 0.0) << step_name;
            EXPECT_LT(braking_speed, 0.010) << step_name << " Stop slows the deck";
            const auto repeat_stop = deck.handle(makeRequest(fx.requests.at("stop")), height_m);
            ASSERT_TRUE(repeat_stop.has_value());
            EXPECT_EQ(encodeHex8(repeat_stop->data), encodeHex8(fx.replies.at("write_ack_control").data()));
            height_m = 0.0225;
            EXPECT_EQ(deck.velocity(height_m, 0.001), 0.0) << step_name << " repeated Stop holds";
        }
        else
        {
            FAIL() << "unknown transcript advance marker: " << where;
        }
    };

    for (const auto &s : fx.transcript)
    {
        advance(s.advance_before, s.step);
        const auto rsp = deck.handle(makeRequest(fx.requests.at(s.request)), height_m);
        ASSERT_TRUE(rsp.has_value()) << s.step;
        EXPECT_EQ(rsp->can_id, 0x587u) << s.step;
        EXPECT_EQ(rsp->can_dlc, 8) << s.step;
        EXPECT_EQ(encodeHex8(rsp->data), encodeHex8(fx.replies.at(s.reply).data())) << s.step;
        advance(s.advance_after, s.step);
        const double v = deck.velocity(height_m, 0.001);
        if (s.motion == "up") EXPECT_GT(v, 0.0) << s.step;
        else if (s.motion == "down") EXPECT_LT(v, 0.0) << s.step;
        else if (s.motion == "zero") EXPECT_EQ(v, 0.0) << s.step;
        else FAIL() << "unknown expected motion: " << s.motion;
    }

    auto foreign = makeRequest(fx.requests.at("up"));
    foreign.can_id |= CAN_EFF_FLAG;
    EXPECT_FALSE(deck.handle(foreign, height_m));
    auto short_frame    = makeRequest(fx.requests.at("up"));
    short_frame.can_dlc = 7;
    EXPECT_FALSE(deck.handle(short_frame, height_m));
    EXPECT_FALSE(deck.handle(makeRequest({0x40, 0x12, 0x27, 0x05, 0, 0, 0, 0}), height_m));
    EXPECT_FALSE(deck.handle(makeRequest({0x23, 0x00, 0x27, 0x01, 0, 0, 0, 0}), height_m));

    const std::string log_text = logs.text();
    EXPECT_NE(log_text.find("[Gazebo/OrgoDeck] motion command dropped: cmd=up reason=alarm"), std::string::npos);
    EXPECT_NE(log_text.find("alarm=1"), std::string::npos);
    EXPECT_NE(log_text.find("[Gazebo/OrgoDeck] motion command dropped: cmd=move_to reason=no_origin"), std::string::npos);
    EXPECT_NE(log_text.find("homed=false"), std::string::npos);
    EXPECT_NE(log_text.find("[Gazebo/OrgoDeck] motion command dropped: cmd=down reason=not_idle"), std::string::npos);
    EXPECT_NE(log_text.find("phase=travel"), std::string::npos);
    EXPECT_NE(log_text.find("reason=unexpected_id"), std::string::npos);
    EXPECT_NE(log_text.find("len=7"), std::string::npos);
    EXPECT_NE(log_text.find("reason=unexpected_len"), std::string::npos);
    EXPECT_NE(log_text.find("index=0x2712 sub=0x05 reason=unknown_query"), std::string::npos);
    EXPECT_NE(log_text.find("index=0x2700 sub=0x01"), std::string::npos);
    EXPECT_NE(log_text.find("reason=unsupported_sub"), std::string::npos);
    EXPECT_NE(log_text.find("phase change: home_up -> home_down"), std::string::npos);
    EXPECT_NE(log_text.find("phase change: home_down -> idle trigger=homing_done"), std::string::npos);
    EXPECT_NE(log_text.find("phase change: braking -> idle trigger=braking_done"), std::string::npos);
    EXPECT_NE(log_text.find("phase change: travel -> idle trigger=arrival"), std::string::npos);
}

TEST(OrgoDeck, QuantizedPulseAndLimitSwitchStayConsistentAtBoundaries)
{
    const auto &fx = loadFixture();
    gazebo_sim::OrgoDeckController deck;

    auto readPulseAndPos = [&](double pulses_continuous) {
        const double height_m = pulses_continuous / gazebo_sim::OrgoDeckController::kPulsesPerM;
        const auto status     = deck.handle(makeRequest(fx.requests.at("query_status")), height_m);
        const auto position   = deck.handle(makeRequest(fx.requests.at("query_position")), height_m);
        EXPECT_TRUE(status.has_value());
        EXPECT_TRUE(position.has_value());
        const auto pos1 = status->data[6];
        const auto pos2 = status->data[7];
        EXPECT_EQ(pos1, pos2);
        const auto c1 = static_cast<int16_t>(position->data[4] | (position->data[5] << 8));
        const auto c2 = static_cast<int16_t>(position->data[6] | (position->data[7] << 8));
        EXPECT_EQ(c1, c2);
        return std::pair<int16_t, uint8_t>{c1, pos1};
    };

    // Bottom boundary: 3.6, 4.0, and 4.4 all round to 4 counts and must report bottom (2).
    for (double p : {3.6, 3.7, 4.0, 4.3, 4.4})
    {
        const auto [counts, pos] = readPulseAndPos(p);
        EXPECT_EQ(counts, 4) << "pulse=" << p;
        EXPECT_EQ(pos, 2u) << "pulse=" << p;
    }
    {
        const auto [counts, pos] = readPulseAndPos(4.6);
        EXPECT_EQ(counts, 5);
        EXPECT_EQ(pos, 1u);
    }

    // Top boundary: 11995.4 -> 11995 (mid=1); 11995.6, 11996.0, 11996.4 -> 11996 (top=4).
    {
        const auto [counts, pos] = readPulseAndPos(11995.4);
        EXPECT_EQ(counts, 11995);
        EXPECT_EQ(pos, 1u);
    }
    for (double p : {11995.6, 11995.7, 11996.0, 11996.3, 11996.4})
    {
        const auto [counts, pos] = readPulseAndPos(p);
        EXPECT_EQ(counts, 11996) << "pulse=" << p;
        EXPECT_EQ(pos, 4u) << "pulse=" << p;
    }
}

TEST(OrgoDeck, SafeHomingFromZeroMidAndTopNeverReportsPrematureHomed)
{
    const auto &fx = loadFixture();

    auto runFullHome = [&](double start_m, double expected_min_s, double expected_max_s) {
        gazebo_sim::OrgoDeckController deck;
        double h = start_m;
        const auto init_status = deck.handle(makeRequest(fx.requests.at("query_status")), h);
        ASSERT_TRUE(init_status.has_value());
        EXPECT_EQ(init_status->data[4], 0x00u);  // unhomed at startup
        EXPECT_EQ(init_status->data[5], 0x00u);  // idle

        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("set_origin")), h).has_value());

        const double dt_s = 0.01;
        double elapsed_s  = 0.0;
        bool reached_top  = (start_m >= gazebo_sim::OrgoDeckController::kTravelM - 0.0001);
        for (int step = 0; step < 3000; ++step)
        {
            const auto st = deck.handle(makeRequest(fx.requests.at("query_status")), h);
            ASSERT_TRUE(st.has_value());
            const double v = deck.velocity(h, dt_s);
            if (v == 0.0)
            {
                const auto done = deck.handle(makeRequest(fx.requests.at("query_status")), h);
                ASSERT_TRUE(done.has_value());
                EXPECT_TRUE(reached_top) << "start_m=" << start_m;
                EXPECT_EQ(done->data[4], 0xf0u) << "start_m=" << start_m;
                EXPECT_EQ(done->data[5], 0x00u) << "start_m=" << start_m;
                EXPECT_EQ(done->data[6], 2u) << "start_m=" << start_m;
                EXPECT_LE(gazebo_sim::OrgoDeckController::quantizePulses(h), 4);
                EXPECT_GE(elapsed_s, expected_min_s) << "start_m=" << start_m;
                EXPECT_LE(elapsed_s, expected_max_s) << "start_m=" << start_m;
                return;
            }
            EXPECT_EQ(st->data[4], 0x0fu) << "must remain homing until arrival (start_m=" << start_m << ")";
            EXPECT_NE(st->data[5], 0x00u) << "must not report idle mid-homing (start_m=" << start_m << ")";
            h += v * dt_s;
            elapsed_s += dt_s;
            if (gazebo_sim::OrgoDeckController::quantizePulses(h) >= 11996) reached_top = true;
        }
        FAIL() << "homing did not converge from start_m=" << start_m;
    };

    // Rig-calibrated defaults: 0.100 m up in ~9.3 s, down in ~8.9 s.
    runFullHome(0.0, 18.0, 18.4);
    runFullHome(0.050, 13.3, 13.8);
    runFullHome(0.100, 8.7, 9.1);

    // Interrupting homing with stop or EMG must leave homed == false.
    {
        gazebo_sim::OrgoDeckController deck;
        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("set_origin")), 0.0).has_value());
        EXPECT_GT(deck.velocity(0.030, 0.01), 0.0);
        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("stop")), 0.030).has_value());
        EXPECT_EQ(deck.velocity(0.0325, 0.01), 0.0);
        EXPECT_FALSE(deck.homed());
    }
    {
        gazebo_sim::OrgoDeckController deck;
        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("set_origin")), 0.0).has_value());
        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("emg_stop")), 0.030).has_value());
        EXPECT_EQ(deck.velocity(0.030, 0.01), 0.0);
        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("emg_stop_clear")), 0.030).has_value());
        EXPECT_FALSE(deck.homed());
    }
}

TEST(OrgoDeck, AsymmetricSpeedsStrokeTimingAndNoOpAtLimit)
{
    const auto &fx = loadFixture();

    // Default speeds match rig .93 measured stroke times (~9.3 s up, ~8.9 s down).
    {
        gazebo_sim::OrgoDeckController deck;
        EXPECT_NEAR(deck.upSpeedMps(), 0.100 / 9.3, 1e-9);
        EXPECT_NEAR(deck.downSpeedMps(), 0.100 / 8.9, 1e-9);

        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("up")), 0.0).has_value());
        double h = 0.0;
        double t_up = 0.0;
        while (true)
        {
            const double v = deck.velocity(h, 0.01);
            if (v == 0.0) break;
            EXPECT_LE(v, deck.upSpeedMps() + 1e-12);
            h += v * 0.01;
            t_up += 0.01;
        }
        EXPECT_NEAR(t_up, 9.3, 0.05);
        EXPECT_GE(gazebo_sim::OrgoDeckController::quantizePulses(h), 11996);

        // Sending UP while already at top stays idle cleanly.
        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("up")), h).has_value());
        const auto st_top = deck.handle(makeRequest(fx.requests.at("query_status")), h);
        ASSERT_TRUE(st_top.has_value());
        EXPECT_EQ(st_top->data[5], 0x00u);
        EXPECT_EQ(st_top->data[6], 4u);

        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("down")), h).has_value());
        double t_down = 0.0;
        while (true)
        {
            const double v = deck.velocity(h, 0.01);
            if (v == 0.0) break;
            EXPECT_GE(v, -deck.downSpeedMps() - 1e-12);
            h += v * 0.01;
            t_down += 0.01;
        }
        EXPECT_NEAR(t_down, 8.9, 0.05);
        EXPECT_LE(gazebo_sim::OrgoDeckController::quantizePulses(h), 4);
    }

    // Custom asymmetric speeds and sanitization of invalid configs.
    {
        gazebo_sim::OrgoDeckController::Config cfg{0, 0.008, 0.014};
        gazebo_sim::OrgoDeckController custom(cfg);
        EXPECT_DOUBLE_EQ(custom.upSpeedMps(), 0.008);
        EXPECT_DOUBLE_EQ(custom.downSpeedMps(), 0.014);
        ASSERT_TRUE(custom.handle(makeRequest(fx.requests.at("up")), 0.0).has_value());
        EXPECT_NEAR(custom.velocity(0.010, 0.01), 0.008, 1e-9);
        ASSERT_TRUE(custom.handle(makeRequest(fx.requests.at("emg_stop")), 0.010).has_value());
        ASSERT_TRUE(custom.handle(makeRequest(fx.requests.at("emg_stop_clear")), 0.010).has_value());
        ASSERT_TRUE(custom.handle(makeRequest(fx.requests.at("down")), 0.050).has_value());
        EXPECT_NEAR(custom.velocity(0.050, 0.01), -0.014, 1e-9);

        gazebo_sim::OrgoDeckController::Config bad{0, -1.0, std::numeric_limits<double>::quiet_NaN()};
        gazebo_sim::OrgoDeckController sanitized(bad);
        EXPECT_NEAR(sanitized.upSpeedMps(), gazebo_sim::OrgoDeckController::kDefaultUpSpeedMps, 1e-9);
        EXPECT_NEAR(sanitized.downSpeedMps(), gazebo_sim::OrgoDeckController::kDefaultDownSpeedMps, 1e-9);
    }
}

TEST(OrgoDeck, LoadDependentUpSpeedCurrentAndOverloadAlarm)
{
    const auto &fx = loadFixture();

    gazebo_sim::OrgoDeckController::Config cfg{};
    cfg.load_speed_drop_per_100kg = 0.15;  // 15% UP slowdown per 100 kg
    cfg.payload_mass_kg           = 200.0; // 30% UP slowdown -> 0.70 * default UP speed
    cfg.overload_mass_kg          = 300.0;

    gazebo_sim::OrgoDeckController deck(cfg);
    EXPECT_NEAR(deck.effectiveUpSpeedMps(), gazebo_sim::OrgoDeckController::kDefaultUpSpeedMps * 0.70, 1e-12);

    // Full UP stroke under 200 kg takes ~9.3 / 0.70 ~= 13.29 s and draws load-elevated current.
    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("up")), 0.0).has_value());
    const auto cur_up = deck.handle(makeRequest(fx.requests.at("query_current")), 0.010);
    ASSERT_TRUE(cur_up.has_value());
    const auto ch1_cur = static_cast<int16_t>(cur_up->data[4] | (cur_up->data[5] << 8));
    const auto ch2_cur = static_cast<int16_t>(cur_up->data[6] | (cur_up->data[7] << 8));
    EXPECT_EQ(ch1_cur, 238);  // 118 no-load + 120 for 200 kg
    EXPECT_EQ(ch2_cur, 238);

    double h    = 0.0;
    double t_up = 0.0;
    while (true)
    {
        const double v = deck.velocity(h, 0.01);
        if (v == 0.0) break;
        EXPECT_LE(v, deck.effectiveUpSpeedMps() + 1e-12);
        h += v * 0.01;
        t_up += 0.01;
    }
    EXPECT_NEAR(t_up, 9.3 / 0.70, 0.08);
    EXPECT_GE(gazebo_sim::OrgoDeckController::quantizePulses(h), 11996);

    // DOWN speed remains governed at nominal downSpeedMps even under load.
    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("down")), h).has_value());
    EXPECT_NEAR(deck.velocity(0.050, 0.01), -deck.downSpeedMps(), 1e-9);
    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("emg_stop")), 0.050).has_value());
    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("emg_stop_clear")), 0.050).has_value());

    // Exceeding overload_mass_kg (350 kg via force API) latches alarm 0x01 on UP and halts.
    deck.setLoadForceN(350.0 * 9.80665);
    EXPECT_NEAR(deck.payloadMassKg(), 350.0, 1e-6);
    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("up")), 0.0).has_value());
    EXPECT_DOUBLE_EQ(deck.velocity(0.0, 0.01), 0.0);
    EXPECT_EQ(deck.alarmCode(), gazebo_sim::OrgoDeckController::kAlarmOverCurrent);
    EXPECT_FALSE(deck.motionReady());

    const auto alm = deck.handle(makeRequest(fx.requests.at("query_alarm")), 0.0);
    ASSERT_TRUE(alm.has_value());
    EXPECT_EQ(alm->data[6], 1u);
    EXPECT_EQ(alm->data[7], gazebo_sim::OrgoDeckController::kAlarmOverCurrent);

    // Standard Alarm Clear clears the latched overload alarm.
    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("alarm_clear")), 0.0).has_value());
    EXPECT_EQ(deck.alarmCode(), 0u);
    EXPECT_TRUE(deck.motionReady());
}

TEST(OrgoDeck, IndependentDualChannelSkewAndDisagreementAlarm)
{
    const auto &fx = loadFixture();

    // 1. Static offset skew (-2.0 mm = -240 pulses): channels report distinct pulses and top limit switches.
    {
        gazebo_sim::OrgoDeckController::Config cfg{};
        cfg.channel2_skew_mm = -2.0;
        gazebo_sim::OrgoDeckController deck(cfg);

        const auto pos = deck.handle(makeRequest(fx.requests.at("query_position")), 0.050);
        ASSERT_TRUE(pos.has_value());
        const auto c1 = static_cast<int16_t>(pos->data[4] | (pos->data[5] << 8));
        const auto c2 = static_cast<int16_t>(pos->data[6] | (pos->data[7] << 8));
        EXPECT_EQ(c1, 6000);
        EXPECT_EQ(c2, 5760);

        const auto st_top = deck.handle(makeRequest(fx.requests.at("query_status")), 0.100);
        ASSERT_TRUE(st_top.has_value());
        EXPECT_EQ(st_top->data[6], 4u);  // Lift 1 at Top (12000 pulses)
        EXPECT_EQ(st_top->data[7], 1u);  // Lift 2 still Middle (11760 pulses)
    }

    // 2. Dynamic speed mismatch (channel2_speed_scale = 0.90) triggers diff alarm (0x10) at >= 3.0 mm skew.
    {
        gazebo_sim::OrgoDeckController::Config cfg{};
        cfg.channel2_speed_scale    = 0.90;
        cfg.diff_alarm_threshold_mm = 3.0;
        gazebo_sim::OrgoDeckController deck(cfg);

        double h = 0.0;
        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("up")), h).has_value());
        bool tripped = false;
        for (int step = 0; step < 1000; ++step)
        {
            const double v = deck.velocity(h, 0.01);
            if (deck.alarmCode() == gazebo_sim::OrgoDeckController::kAlarmDiffError)
            {
                EXPECT_DOUBLE_EQ(v, 0.0);
                tripped = true;
                break;
            }
            ASSERT_GT(v, 0.0);
            h += v * 0.01;
        }
        ASSERT_TRUE(tripped);
        // 10% skew crosses 3.0 mm right at ~30 mm travel.
        EXPECT_NEAR(h, 0.030, 0.001);
        EXPECT_GE(std::abs(gazebo_sim::OrgoDeckController::quantizePulses(h) - deck.channel2Pulses(h)), 360);

        const auto alm = deck.handle(makeRequest(fx.requests.at("query_alarm")), h);
        ASSERT_TRUE(alm.has_value());
        EXPECT_EQ(alm->data[6], 1u);
        EXPECT_EQ(alm->data[7], gazebo_sim::OrgoDeckController::kAlarmDiffError);

        ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("alarm_clear")), h).has_value());
        EXPECT_EQ(deck.alarmCode(), 0u);
    }
}

TEST(OrgoDeck, PostLoweringSettleDelayHoldsMotionReadyUntilElapsed)
{
    const auto &fx = loadFixture();

    gazebo_sim::OrgoDeckController::Config cfg{};
    cfg.post_lower_settle_s = 7.3;  // Matches rig .93 measured post-bottom settle window
    gazebo_sim::OrgoDeckController deck(cfg);

    // Raising to top finishes immediately with zero settle delay.
    double h = 0.0;
    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("up")), h).has_value());
    while (true)
    {
        const double v = deck.velocity(h, 0.01);
        if (v == 0.0) break;
        h += v * 0.01;
    }
    EXPECT_FALSE(deck.settling());
    EXPECT_TRUE(deck.motionReady());
    EXPECT_DOUBLE_EQ(deck.settleRemainingS(), 0.0);

    // Lowering to bottom enters Settling for 7.3 s: physical motion stops, run_state is idle,
    // motor reports non-zero settle current (>= 50 mA), and new motion commands are dropped.
    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("down")), h).has_value());
    while (true)
    {
        const double v = deck.velocity(h, 0.01);
        if (v == 0.0) break;
        h += v * 0.01;
    }
    EXPECT_LE(gazebo_sim::OrgoDeckController::quantizePulses(h), 4);
    EXPECT_TRUE(deck.settling());
    EXPECT_FALSE(deck.motionReady());
    EXPECT_NEAR(deck.settleRemainingS(), 7.3, 1e-9);

    const auto st = deck.handle(makeRequest(fx.requests.at("query_status")), h);
    ASSERT_TRUE(st.has_value());
    EXPECT_EQ(st->data[5], 0x00u);  // RUN_IDLE so host move tracker sees bottom arrival
    EXPECT_EQ(st->data[6], 2u);     // Bottom limit switch

    const auto cur = deck.handle(makeRequest(fx.requests.at("query_current")), h);
    ASSERT_TRUE(cur.has_value());
    const auto c1_mA = static_cast<int16_t>(cur->data[4] | (cur->data[5] << 8)) * 10;
    const auto c2_mA = static_cast<int16_t>(cur->data[6] | (cur->data[7] << 8)) * 10;
    EXPECT_GE(c1_mA + c2_mA, 50);

    // UP command sent mid-settle is dropped and velocity stays 0.
    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("up")), h).has_value());
    EXPECT_DOUBLE_EQ(deck.velocity(h, 0.1), 0.0);
    EXPECT_TRUE(deck.settling());

    // Advance to 7.2 s elapsed (still 0.1 s remaining -> not ready yet).
    for (int i = 0; i < 71; ++i) EXPECT_DOUBLE_EQ(deck.velocity(h, 0.1), 0.0);
    EXPECT_TRUE(deck.settling());
    EXPECT_FALSE(deck.motionReady());

    // Advance another 0.2 s (past 7.3 s) -> settling finishes, current returns to 0, UP works again.
    EXPECT_DOUBLE_EQ(deck.velocity(h, 0.2), 0.0);
    EXPECT_FALSE(deck.settling());
    EXPECT_TRUE(deck.motionReady());
    EXPECT_DOUBLE_EQ(deck.settleRemainingS(), 0.0);

    const auto cur_done = deck.handle(makeRequest(fx.requests.at("query_current")), h);
    ASSERT_TRUE(cur_done.has_value());
    EXPECT_EQ(cur_done->data[4], 0u);
    EXPECT_EQ(cur_done->data[6], 0u);

    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("up")), h).has_value());
    EXPECT_GT(deck.velocity(h, 0.01), 0.0);
}

TEST(OrgoDeck, LiveDynamicLoadEstimatorPreservesEmptyBaselineSlowsRolltainerAndTripsOverload)
{
    const auto &fx = loadFixture();
    constexpr double kG = gazebo_sim::OrgoDeckLoadEstimator::kGravityMps2;

    gazebo_sim::OrgoDeckController::Config ctrl_cfg{};
    ctrl_cfg.load_speed_drop_per_100kg = 0.15;
    ctrl_cfg.payload_mass_kg           = 0.0;
    ctrl_cfg.overload_mass_kg          = 300.0;
    gazebo_sim::OrgoDeckController deck(ctrl_cfg);

    gazebo_sim::OrgoDeckLoadEstimator::Config est_cfg{};
    est_cfg.static_fallback_mass_kg = 0.0;
    est_cfg.filter_tau_s            = 0.08;
    est_cfg.contact_hold_s          = 0.10;
    gazebo_sim::OrgoDeckLoadEstimator est(est_cfg);

    // 1. Empty deck: zero contact -> exact baseline UP speed and baseline idle/UP current.
    for (int i = 0; i < 100; ++i)
    {
        deck.setLoadForceN(est.step(0.0, false, 0.001));
    }
    EXPECT_DOUBLE_EQ(est.filteredForceN(), 0.0);
    EXPECT_DOUBLE_EQ(deck.effectiveUpSpeedMps(), gazebo_sim::OrgoDeckController::kDefaultUpSpeedMps);
    ASSERT_TRUE(deck.handle(makeRequest(fx.requests.at("up")), 0.0).has_value());
    const auto cur_empty = deck.handle(makeRequest(fx.requests.at("query_current")), 0.010);
    ASSERT_TRUE(cur_empty.has_value());
    const auto ch1_empty = static_cast<int16_t>(cur_empty->data[4] | (cur_empty->data[5] << 8));
    EXPECT_EQ(ch1_empty, 118);

    // 2. 45 kg rolltainer rests on deck: smooth convergence, drops UP speed by ~6.75%, raises current.
    for (int i = 0; i < 600; ++i)
    {
        deck.setLoadForceN(est.step(45.0 * kG, true, 0.001));
    }
    EXPECT_NEAR(est.filteredMassKg(), 45.0, 0.05);
    EXPECT_NEAR(deck.effectiveUpSpeedMps(),
                gazebo_sim::OrgoDeckController::kDefaultUpSpeedMps * (1.0 - 0.15 * 0.45), 1e-5);
    const auto cur_45 = deck.handle(makeRequest(fx.requests.at("query_current")), 0.020);
    ASSERT_TRUE(cur_45.has_value());
    const auto ch1_45 = static_cast<int16_t>(cur_45->data[4] | (cur_45->data[5] << 8));
    EXPECT_EQ(ch1_45, 145);  // 118 + round(60 * 0.45 = 27)
    EXPECT_EQ(deck.alarmCode(), 0u);

    // 3. Transient 20 ms DART contact flicker (< 100 ms hold) does NOT drop sensed load.
    for (int i = 0; i < 20; ++i)
    {
        deck.setLoadForceN(est.step(0.0, false, 0.001));
    }
    EXPECT_NEAR(est.filteredMassKg(), 45.0, 0.05);

    // 4. Unloading (no contact for 1.0 s) decays cleanly back to static fallback (0 kg).
    for (int i = 0; i < 1000; ++i)
    {
        deck.setLoadForceN(est.step(0.0, false, 0.001));
    }
    EXPECT_NEAR(est.filteredMassKg(), 0.0, 0.01);

    // 5. Overloaded 350 kg dynamic load trips alarm 0x01 during UP stroke.
    for (int i = 0; i < 400; ++i)
    {
        deck.setLoadForceN(est.step(350.0 * kG, true, 0.001));
    }
    EXPECT_GT(est.filteredMassKg(), 300.0);
    EXPECT_DOUBLE_EQ(deck.velocity(0.030, 0.001), 0.0);
    EXPECT_EQ(deck.alarmCode(), gazebo_sim::OrgoDeckController::kAlarmOverCurrent);

    // 6. Static SDF fallback mass is preserved when unloaded & restored on reset().
    est_cfg.static_fallback_mass_kg = 25.0;
    est.reset(est_cfg);
    EXPECT_NEAR(est.filteredMassKg(), 25.0, 1e-9);
    est.step(std::numeric_limits<double>::quiet_NaN(), true, 0.01);
    EXPECT_NEAR(est.filteredMassKg(), 25.0, 1e-9);
}
}  // namespace
