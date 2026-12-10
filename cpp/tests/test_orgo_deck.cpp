#include "../orgo_lift/OrgoDeckController.h"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>
#include <spdlog/sinks/ringbuffer_sink.h>

#include <algorithm>
#include <array>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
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
}  // namespace
