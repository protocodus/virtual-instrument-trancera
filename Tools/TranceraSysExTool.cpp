#include "../Source/DSP/TranceraControls.h"
#include "../Source/DSP/TranceraSysEx.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

namespace fs = std::filesystem;
using namespace trancera;
using namespace trancera::sysex;

namespace
{
constexpr const char* kDefaultDeviceVersion = "0.9.9f2";

std::string formatRepatchNumber (const ControlInfo& info, int value)
{
    if (info.steps > 0)
        return std::to_string (value - info.min);
    const double norm = static_cast<double> (value - info.min) / static_cast<double> (info.max - info.min);
    const double rounded = std::round (norm * 1e12) / 1e12 + 0.0;
    char buf[64] {};
    std::snprintf (buf, sizeof (buf), "%.12f", rounded);
    std::string s (buf);
    while (! s.empty() && s.back() == '0')
        s.pop_back();
    if (! s.empty() && s.back() == '.')
        s.pop_back();
    if (s.empty() || s == "-0")
        s = "0";
    return s;
}

std::string encodePerformanceRepatchXml (const Performance& perf, std::string_view deviceVersion,
                                         bool dacOn, bool mirrorBWhenSingle = true)
{
    std::ostringstream oss;
    oss << "<?xml version=\"1.0\"?>\n"
        << "<JukeboxPatch version=\"1.0\">\n"
        << "  <DeviceNameInEnglish>Trancera Virtual Analog Synth</DeviceNameInEnglish>\n"
        << "  <Properties deviceProductID=\"cz.protocodus.Trancera\" deviceVersion=\"" << deviceVersion << "\">\n"
        << "    <Object name=\"custom_properties\">\n";

    // 1. All 74 Part A controls (256..329).
    for (int i = 0; i < kControlCount; ++i)
    {
        const ControlInfo& info = kControls[static_cast<std::size_t> (i)];
        const int v = controlValue (perf.upper, i);
        oss << "      <Value property=\"" << info.id << "\" type=\"number\">"
            << formatRepatchNumber (info, v) << "</Value>\n";
    }

    // 2. All 5 Performance controls (330..334).
    for (int i = 0; i < kPerfControlCount; ++i)
    {
        const ControlInfo& info = kPerformanceControls[static_cast<std::size_t> (i)];
        const int v = performanceControlValue (perf, i);
        oss << "      <Value property=\"" << info.id << "\" type=\"number\">"
            << formatRepatchNumber (info, v) << "</Value>\n";
    }

    // 3. All 65 Part B per-part controls (400..464).
    const Patch& partBSource = (mirrorBWhenSingle && perf.keyMode == KeyMode::Single) ? perf.upper : perf.lower;
    for (int i = 0; i < kControlCount; ++i)
    {
        if (! isPerPartControl (i))
            continue;
        const ControlInfo& info = kControls[static_cast<std::size_t> (i)];
        const int v = controlValue (partBSource, i);
        oss << "      <Value property=\"b_" << info.id << "\" type=\"number\">"
            << formatRepatchNumber (info, v) << "</Value>\n";
    }

    // 4. Analog DAC switch (1001).
    oss << "      <Value property=\"analog_color\" type=\"number\">" << (dacOn ? "1" : "0") << "</Value>\n"
        << "    </Object>\n"
        << "  </Properties>\n"
        << "</JukeboxPatch>\n";
    return oss.str();
}

std::string extractAttr (std::string_view tag, std::string_view attrName)
{
    const std::string needle = std::string (attrName) + "=\"";
    const auto p = tag.find (needle);
    if (p == std::string_view::npos)
        return {};
    const auto start = p + needle.size();
    const auto end = tag.find ('"', start);
    if (end == std::string_view::npos)
        return {};
    return std::string (tag.substr (start, end - start));
}

bool decodePerformanceRepatchXml (std::string_view xml, Performance& outPerf, bool& outDacOn)
{
    outPerf = Performance {};
    outDacOn = true;

    std::map<std::string, int> byId;
    for (int i = 0; i < kControlCount; ++i)
        byId.emplace (kControls[static_cast<std::size_t> (i)].id, i);

    std::map<std::string, int> byPerfId;
    for (int i = 0; i < kPerfControlCount; ++i)
        byPerfId.emplace (kPerformanceControls[static_cast<std::size_t> (i)].id, i);

    auto decodeNum = [] (const ControlInfo& info, double val) noexcept -> int
    {
        return info.steps > 0
            ? info.min + static_cast<int> (std::clamp (std::floor (val + 0.5), 0.0, static_cast<double> (info.steps - 1)))
            : info.min + static_cast<int> (std::floor (std::clamp (val, 0.0, 1.0) * static_cast<double> (info.max - info.min) + 0.5));
    };

    int matchedControls = 0;
    bool hasPartB = false;
    std::size_t pos = 0;
    while (pos < xml.size())
    {
        const auto open = xml.find ("<Value", pos);
        if (open == std::string_view::npos)
            break;
        const auto gt = xml.find ('>', open);
        if (gt == std::string_view::npos)
            break;
        if (gt > open && xml[gt - 1] == '/')
        {
            pos = gt + 1;
            continue;
        }
        const auto close = xml.find ("</Value>", gt + 1);
        if (close == std::string_view::npos)
            break;

        const std::string_view tag = xml.substr (open, gt - open + 1);
        const std::string prop = extractAttr (tag, "property");
        const std::string type = extractAttr (tag, "type");
        if (! prop.empty() && (type.empty() || type == "number"))
        {
            const std::string valStr (xml.substr (gt + 1, close - (gt + 1)));
            char* endPtr = nullptr;
            const double val = std::strtod (valStr.c_str(), &endPtr);
            if (endPtr != valStr.c_str() && std::isfinite (val))
            {
                if (prop == "analog_color")
                {
                    outDacOn = val >= 0.5;
                }
                else if (auto pit = byPerfId.find (prop); pit != byPerfId.end())
                {
                    const int idx = pit->second;
                    applyPerformanceControl (outPerf, idx, decodeNum (kPerformanceControls[static_cast<std::size_t> (idx)], val));
                    ++matchedControls;
                }
                else if (auto it = byId.find (prop); it != byId.end())
                {
                    const int idx = it->second;
                    applyControl (outPerf.upper, idx, decodeNum (kControls[static_cast<std::size_t> (idx)], val));
                    ++matchedControls;
                }
                else if (prop.rfind ("b_", 0) == 0)
                {
                    if (auto bit = byId.find (prop.substr (2)); bit != byId.end())
                    {
                        const int idx = bit->second;
                        if (isPerPartControl (idx))
                        {
                            applyControl (outPerf.lower, idx, decodeNum (kControls[static_cast<std::size_t> (idx)], val));
                            hasPartB = true;
                            ++matchedControls;
                        }
                    }
                }
            }
        }
        pos = close + 8;
    }
    if (! hasPartB)
        outPerf.lower = outPerf.upper;
    return matchedControls > 0;
}

std::vector<std::uint8_t> readBinaryFile (const fs::path& p, std::string& err)
{
    std::ifstream f (p, std::ios::binary | std::ios::ate);
    if (! f)
    {
        err = "cannot open file: " + p.string();
        return {};
    }
    const auto sz = f.tellg();
    if (sz < 0)
    {
        err = "cannot size file: " + p.string();
        return {};
    }
    std::vector<std::uint8_t> buf (static_cast<std::size_t> (sz));
    f.seekg (0);
    if (sz > 0 && ! f.read (reinterpret_cast<char*> (buf.data()), sz))
    {
        err = "read error: " + p.string();
        return {};
    }
    return buf;
}

std::string sanitizeFilename (std::string_view name)
{
    std::string out;
    out.reserve (name.size());
    for (const char ch : name)
    {
        const auto uc = static_cast<unsigned char> (ch);
        if (uc < 0x20 || ch == '/' || ch == '\\' || ch == ':' || ch == '*' || ch == '?'
            || ch == '"' || ch == '<' || ch == '>' || ch == '|')
            out.push_back ('_');
        else
            out.push_back (ch);
    }
    while (! out.empty() && (out.back() == ' ' || out.back() == '.'))
        out.pop_back();
    while (! out.empty() && out.front() == ' ')
        out.erase (out.begin());
    return out.empty() ? std::string ("Patch") : out;
}

std::string escapePyString (std::string_view s)
{
    std::string out;
    out.reserve (s.size() + 4);
    for (const char ch : s)
    {
        if (ch == '\\' || ch == '\'')
            out.push_back ('\\');
        out.push_back (ch);
    }
    return out;
}

const char* keyModeName (KeyMode m) noexcept
{
    switch (m)
    {
        case KeyMode::Single: return "Single";
        case KeyMode::Dual:   return "Dual";
        case KeyMode::Split:  return "Split";
    }
    return "Single";
}

const char* wave1Name (Wave1 w) noexcept
{
    static constexpr std::array<const char*, 7> kNames {
        "SuperSaw", "TriMod", "Noise", "Feedback", "Square", "Saw", "Triangle"
    };
    const auto i = static_cast<std::size_t> (w);
    return i < kNames.size() ? kNames[i] : "Unknown";
}

struct TargetSlot
{
    bool isPerformance { false };
    bool isBank { false };
    SlotKind kind { SlotKind::TempUpper };
    int index { 0 }; // for UserPatch 0..127; for Performance -1=Temp, 0..63=P11..P88, -2=perf-bank
};

bool parseSlotArg (const std::string& s, TargetSlot& out)
{
    out = TargetSlot {};
    if (s == "temp" || s == "temp-upper") { out.kind = SlotKind::TempUpper; out.index = 0; return true; }
    if (s == "temp-lower") { out.kind = SlotKind::TempLower; out.index = 0; return true; }
    if (s == "bank") { out.isBank = true; out.kind = SlotKind::UserPatch; out.index = -1; return true; }
    if (s == "perf-temp" || s == "perf") { out.isPerformance = true; out.index = -1; return true; }
    if (s == "perf-bank") { out.isPerformance = true; out.isBank = true; out.index = -2; return true; }

    std::string t = s;
    for (char& ch : t)
        ch = static_cast<char> (std::toupper (static_cast<unsigned char> (ch)));
    if (t.rfind ("U-", 0) == 0 || t.rfind ("U:", 0) == 0)
        t = t.substr (2);
    if (t.size() == 3 && (t[0] == 'A' || t[0] == 'B')
        && t[1] >= '1' && t[1] <= '8' && t[2] >= '1' && t[2] <= '8')
    {
        out.kind = SlotKind::UserPatch;
        out.index = (t[0] == 'B' ? 64 : 0) + (t[1] - '1') * 8 + (t[2] - '1');
        return true;
    }

    std::string pt = s;
    for (char& ch : pt)
        ch = static_cast<char> (std::toupper (static_cast<unsigned char> (ch)));
    if (pt.rfind ("P-", 0) == 0 || pt.rfind ("P:", 0) == 0)
        pt = "P" + pt.substr (2);
    if (pt.size() == 3 && pt[0] == 'P' && pt[1] >= '1' && pt[1] <= '8' && pt[2] >= '1' && pt[2] <= '8')
    {
        out.isPerformance = true;
        out.index = (pt[1] - '1') * 8 + (pt[2] - '1');
        return true;
    }
    return false;
}

std::string formatPerfSlotLabel (int slotIndex)
{
    if (slotIndex < 0)
        return "Temp Perf";
    const int i = std::clamp (slotIndex, 0, 63);
    return "P-" + std::to_string (i / 8 + 1) + std::to_string (i % 8 + 1);
}

struct ExportRepatchItem
{
    std::string name;
    std::string slotLabel;
    bool isLowerSplit { false };
    Performance perf;
};

void formatDictItems (std::ostringstream& oss, const std::vector<std::pair<std::string, int>>& items, const std::string& indent)
{
    if (items.empty())
    {
        oss << "dict()";
        return;
    }
    oss << "dict(";
    for (std::size_t i = 0; i < items.size(); ++i)
    {
        if (i > 0)
            oss << ", ";
        if (i > 0 && (i % 6) == 0)
            oss << "\n" << indent << "     ";
        oss << items[i].first << "=" << items[i].second;
    }
    oss << ")";
}

std::string buildPythonPresetEntry (const std::string& category, const std::string& tier,
                                    const std::string& name, bool inRoot, const Performance& perf, bool dacOn)
{
    std::ostringstream oss;
    oss << "    ('" << escapePyString (category) << "', '" << escapePyString (tier) << "', '"
        << escapePyString (name) << "', " << (inRoot ? "True" : "False") << ", ";

    auto collectPerPart = [] (const Patch& p)
    {
        std::vector<std::pair<std::string, int>> items;
        for (int i = 0; i < kControlCount; ++i)
        {
            if (! isPerPartControl (i))
                continue;
            const int v = controlValue (p, i);
            if (v != kControls[static_cast<std::size_t> (i)].initial)
                items.emplace_back (kControls[static_cast<std::size_t> (i)].id, v);
        }
        return items;
    };

    if (perf.keyMode == KeyMode::Single)
    {
        std::vector<std::pair<std::string, int>> items;
        for (int i = 0; i < kControlCount; ++i)
        {
            const int v = controlValue (perf.upper, i);
            if (v != kControls[static_cast<std::size_t> (i)].initial)
                items.emplace_back (kControls[static_cast<std::size_t> (i)].id, v);
        }
        if (! dacOn)
            items.emplace_back ("analog_color", 0);
        formatDictItems (oss, items, "        ");
        oss << "),";
        return oss.str();
    }

    const bool isSplit = perf.keyMode == KeyMode::Split;
    oss << (isSplit ? "split(\n        " : "dual(\n        ");
    formatDictItems (oss, collectPerPart (perf.upper), "        ");
    oss << ",\n        ";
    formatDictItems (oss, collectPerPart (perf.lower), "        ");

    std::vector<std::pair<std::string, int>> kwargs;
    if (isSplit)
        kwargs.emplace_back ("split_point", perf.splitPoint);
    if (perf.partDetune != 0)
        kwargs.emplace_back ("part_detune", perf.partDetune);
    if (static_cast<int> (perf.voiceAssign) != 2)
        kwargs.emplace_back ("voice_assign", static_cast<int> (perf.voiceAssign));
    if (static_cast<int> (perf.arpDestination) != 0)
        kwargs.emplace_back ("arp_dest", static_cast<int> (perf.arpDestination));

    for (int i = 0; i < kControlCount; ++i)
    {
        if (isPerPartControl (i))
            continue;
        const int v = controlValue (perf.upper, i);
        if (v != kControls[static_cast<std::size_t> (i)].initial)
            kwargs.emplace_back (kControls[static_cast<std::size_t> (i)].id, v);
    }
    if (! dacOn)
        kwargs.emplace_back ("analog_color", 0);

    if (! kwargs.empty())
    {
        oss << ",\n        ";
        for (std::size_t i = 0; i < kwargs.size(); ++i)
        {
            if (i > 0)
                oss << ", ";
            oss << kwargs[i].first << "=" << kwargs[i].second;
        }
    }
    oss << ")),";
    return oss.str();
}

void printUsage()
{
    std::cerr <<
        "TranceraSysEx — JP-8000 / JP-8080 .syx/.mid <-> Reason .repatch (0.9.9) & Python preset converter\n\n"
        "Usage:\n"
        "  TranceraSysEx info <input.syx|.mid> [--lenient]\n"
        "  TranceraSysEx to-repatch <input.syx|.mid> <out.repatch|out_dir> [options]\n"
        "      --version VER    deviceVersion attribute (default " << kDefaultDeviceVersion << ")\n"
        "      --dac on|off     analog_color property value (default on)\n"
        "      --split-parts    also emit individual Upper/Lower single-part files\n"
        "      --all-parts      alias for --split-parts\n"
        "      --lenient        import packets even if checksum fails\n"
        "  TranceraSysEx to-syx <in.repatch|in_dir>... <out.syx> [options]\n"
        "      --format jp8080|jp8000  target hardware SysEx format (default jp8080)\n"
        "      --device-id N           Roland Device ID 17..32 or 0x10..0x1F (default 17)\n"
        "      --slot SLOT             temp | bank | A11..B88 | perf-temp | perf-bank | P11..P88\n"
        "      --name TEXT             override 16-char patch name for single-file export\n"
        "      --flat                  do not split 248-byte JP-8080 dumps at 242 bytes\n"
        "  TranceraSysEx to-python <input.syx|.mid|.repatch>... [options]\n"
        "      --category CAT   factory_presets.py category (default Vintage)\n"
        "      --tier TIER      simple | mid | complex (default complex)\n"
        "      --name TEXT      override preset name for single-item input\n"
        "      --in-root        mark preset as root highlight (True)\n"
        "      --dac on|off     override analog_color for SysEx inputs (default on)\n"
        "      --lenient        import SysEx packets even if checksum fails\n";
}
} // namespace

int main (int argc, char** argv)
{
    if (argc < 2)
    {
        printUsage();
        return 1;
    }

    const std::string cmd = argv[1];
    if (cmd == "-h" || cmd == "--help")
    {
        printUsage();
        return 0;
    }

    if (cmd == "info")
    {
        if (argc < 3) { printUsage(); return 1; }
        bool lenient = false;
        fs::path input;
        for (int i = 2; i < argc; ++i)
        {
            const std::string arg = argv[i];
            if (arg == "--lenient") lenient = true;
            else if (input.empty()) input = arg;
            else { std::cerr << "Unexpected argument: " << arg << "\n"; return 1; }
        }
        std::string err;
        const auto bytes = readBinaryFile (input, err);
        if (! err.empty()) { std::cerr << err << "\n"; return 1; }
        const ParseResult res = parseStream (bytes.data(), bytes.size(), ! lenient);
        std::cout << "File: " << input.string() << "\n"
                  << "Packets parsed: " << res.messagesParsed
                  << ", bad checksums: " << res.badChecksums
                  << ", ignored: " << res.ignoredMessages
                  << ", patches: " << res.patches.size()
                  << ", performances: " << res.performances.size() << "\n";
        for (std::size_t i = 0; i < res.performances.size(); ++i)
        {
            const PerformanceRecord& pr = res.performances[i];
            std::cout << "  [Perf " << (i + 1) << "] " << formatPerfSlotLabel (pr.slotIndex)
                      << " | " << (pr.detectedFormat == Format::JP8080 ? "JP-8080" : "JP-8000")
                      << " | " << keyModeName (pr.performance.keyMode)
                      << " | \"" << pr.name << "\""
                      << " | A:" << wave1Name (pr.performance.upper.osc1.wave)
                      << " B:" << wave1Name (pr.performance.lower.osc1.wave)
                      << " Detune:" << pr.performance.partDetune;
            if (pr.performance.keyMode == KeyMode::Split)
                std::cout << " Split:" << pr.performance.splitPoint;
            if (pr.checksumErrors)
                std::cout << " [ChecksumError]";
            std::cout << "\n";
        }
        for (std::size_t i = 0; i < res.patches.size(); ++i)
        {
            const PatchRecord& rec = res.patches[i];
            std::cout << "  [" << (i + 1) << "] " << formatSlotLabel (rec.slotKind, rec.slotIndex)
                      << " | " << (rec.detectedFormat == Format::JP8080 ? "JP-8080" : "JP-8000")
                      << " | \"" << rec.name << "\"";
            if (rec.warnings.hasVelocityMatrix) std::cout << " [VelMatrix]";
            if (rec.warnings.osc2NoiseMappedToTriangle) std::cout << " [Osc2:Noise->Tri]";
            if (rec.warnings.distortionMappedToChorus) std::cout << " [FX:Dist->Chorus]";
            if (rec.warnings.checksumErrors) std::cout << " [ChecksumError]";
            std::cout << "\n";
        }
        return (res.patches.empty() && res.performances.empty()) ? 2 : 0;
    }

    if (cmd == "to-repatch")
    {
        fs::path input, output;
        std::string version = kDefaultDeviceVersion;
        bool dacOn = true;
        bool splitParts = false;
        bool lenient = false;

        for (int i = 2; i < argc; ++i)
        {
            const std::string arg = argv[i];
            if (arg == "--version" && i + 1 < argc) version = argv[++i];
            else if (arg == "--dac" && i + 1 < argc) { const std::string v = argv[++i]; dacOn = (v != "off" && v != "0" && v != "false"); }
            else if (arg == "--all-parts" || arg == "--split-parts") splitParts = true;
            else if (arg == "--lenient") lenient = true;
            else if (input.empty()) input = arg;
            else if (output.empty()) output = arg;
            else { std::cerr << "Unknown or duplicate argument: " << arg << "\n"; return 1; }
        }
        if (input.empty() || output.empty()) { printUsage(); return 1; }

        std::string err;
        const auto bytes = readBinaryFile (input, err);
        if (! err.empty()) { std::cerr << err << "\n"; return 1; }
        const ParseResult res = parseStream (bytes.data(), bytes.size(), ! lenient);
        if (res.patches.empty() && res.performances.empty())
        {
            std::cerr << "No JP-8000/JP-8080 patch dumps found in " << input.string()
                      << " (bad checksums: " << res.badChecksums << ")\n";
            return 2;
        }

        std::vector<ExportRepatchItem> items;
        std::set<std::tuple<SlotKind, int>> coveredSlots;

        if (! splitParts)
        {
            for (const PerformanceRecord& pr : res.performances)
            {
                Performance baked = pr.performance;
                bakeVelocityMatrixToControls (baked.upper);
                bakeVelocityMatrixToControls (baked.lower);
                items.push_back ({ pr.name, formatPerfSlotLabel (pr.slotIndex), false, std::move (baked) });
                const SlotKind upKind = pr.slotIndex < 0 ? SlotKind::TempUpper : SlotKind::PerfUpper;
                const SlotKind loKind = pr.slotIndex < 0 ? SlotKind::TempLower : SlotKind::PerfLower;
                const int idxMatch = pr.slotIndex < 0 ? 0 : pr.slotIndex;
                coveredSlots.emplace (upKind, idxMatch);
                coveredSlots.emplace (loKind, idxMatch);
            }
        }

        for (PatchRecord rec : res.patches)
        {
            if (! splitParts && coveredSlots.count ({ rec.slotKind, rec.slotIndex }) > 0)
                continue;
            bakeVelocityMatrixToControls (rec.patch);
            Performance single;
            single.keyMode = KeyMode::Single;
            single.upper = rec.patch;
            single.lower = rec.patch;
            const bool isLower = rec.slotKind == SlotKind::TempLower || rec.slotKind == SlotKind::PerfLower;
            items.push_back ({ rec.name, formatSlotLabel (rec.slotKind, rec.slotIndex), isLower, std::move (single) });
        }

        const bool singleFileTarget = items.size() == 1 && output.extension() == ".repatch";
        if (singleFileTarget)
        {
            if (output.has_parent_path())
                fs::create_directories (output.parent_path());
            std::ofstream out (output, std::ios::binary);
            if (! out) { std::cerr << "Cannot write " << output.string() << "\n"; return 1; }
            out << encodePerformanceRepatchXml (items[0].perf, version, dacOn, items[0].perf.keyMode == KeyMode::Single);
            std::cout << "Wrote " << output.string() << " (" << items[0].name << ")\n";
            return 0;
        }

        fs::create_directories (output);
        std::map<std::string, int> usedNames;
        int written = 0;
        for (const ExportRepatchItem& item : items)
        {
            std::string base = sanitizeFilename (item.name);
            if (items.size() > 1 && item.isLowerSplit)
                base += " (" + item.slotLabel + ")";
            std::string stem = base;
            const int n = ++usedNames[stem];
            if (n > 1)
                stem += " (" + item.slotLabel + "_" + std::to_string (n) + ")";
            const fs::path dst = output / (stem + ".repatch");
            std::ofstream out (dst, std::ios::binary);
            if (! out) { std::cerr << "Cannot write " << dst.string() << "\n"; return 1; }
            out << encodePerformanceRepatchXml (item.perf, version, dacOn, item.perf.keyMode == KeyMode::Single);
            ++written;
        }
        std::cout << "Wrote " << written << " .repatch file(s) to " << output.string() << "\n";
        return 0;
    }

    if (cmd == "to-syx")
    {
        Format format = Format::JP8080;
        std::uint8_t deviceId = kDefaultDeviceId;
        bool slotExplicit = false;
        TargetSlot targetSlot {};
        std::string overrideName;
        bool hardwareSplit = true;
        std::vector<fs::path> positional;

        for (int i = 2; i < argc; ++i)
        {
            const std::string arg = argv[i];
            if (arg == "--format" && i + 1 < argc)
            {
                const std::string f = argv[++i];
                if (f == "jp8000" || f == "8000") format = Format::JP8000;
                else if (f == "jp8080" || f == "8080") format = Format::JP8080;
                else { std::cerr << "Unknown format: " << f << "\n"; return 1; }
            }
            else if (arg == "--device-id" && i + 1 < argc)
            {
                const std::string val = argv[++i];
                const bool isHex = val.rfind ("0x", 0) == 0 || val.rfind ("0X", 0) == 0;
                const int raw = std::stoi (val, nullptr, isHex ? 16 : 10);
                if (! isHex && raw >= 17 && raw <= 32) deviceId = static_cast<std::uint8_t> (0x10 + (raw - 17));
                else if (isHex && raw >= 0x10 && raw <= 0x1F) deviceId = static_cast<std::uint8_t> (raw);
                else { std::cerr << "Device ID must be 17..32 or 0x10..0x1F\n"; return 1; }
            }
            else if (arg == "--slot" && i + 1 < argc)
            {
                if (! parseSlotArg (argv[++i], targetSlot))
                {
                    std::cerr << "Invalid slot (expected temp, bank, A11..B88, perf-temp, perf-bank, or P11..P88)\n";
                    return 1;
                }
                slotExplicit = true;
            }
            else if (arg == "--name" && i + 1 < argc)
                overrideName = argv[++i];
            else if (arg == "--flat")
                hardwareSplit = false;
            else
                positional.emplace_back (arg);
        }

        if (positional.size() < 2) { printUsage(); return 1; }
        const fs::path output = positional.back();
        positional.pop_back();

        std::vector<fs::path> inputs;
        for (const fs::path& in : positional)
        {
            if (fs::is_directory (in))
            {
                std::vector<fs::path> dirFiles;
                for (const auto& entry : fs::directory_iterator (in))
                    if (entry.is_regular_file() && entry.path().extension() == ".repatch")
                        dirFiles.push_back (entry.path());
                std::sort (dirFiles.begin(), dirFiles.end());
                inputs.insert (inputs.end(), dirFiles.begin(), dirFiles.end());
            }
            else
            {
                inputs.push_back (in);
            }
        }
        if (inputs.empty()) { std::cerr << "No .repatch files found\n"; return 1; }

        struct LoadedRepatch
        {
            std::string name;
            Performance perf;
        };
        std::vector<LoadedRepatch> loaded;
        bool anyMultipart = false;
        for (const fs::path& in : inputs)
        {
            std::string err;
            const auto raw = readBinaryFile (in, err);
            if (! err.empty()) { std::cerr << err << "\n"; return 1; }
            const std::string xml (raw.begin(), raw.end());
            Performance perf;
            bool dacOn = true;
            if (! decodePerformanceRepatchXml (xml, perf, dacOn))
            {
                std::cerr << "No valid Trancera properties in " << in.string() << "\n";
                return 1;
            }
            if (perf.keyMode != KeyMode::Single)
                anyMultipart = true;
            const std::string name = (! overrideName.empty() && inputs.size() == 1)
                ? overrideName
                : in.stem().string();
            loaded.push_back ({ sanitizePatchName (name), perf });
        }

        std::vector<std::uint8_t> syx;
        const bool exportAsPerformances = (slotExplicit && targetSlot.isPerformance)
                                          || (! (slotExplicit && targetSlot.isBank) && anyMultipart);

        if (exportAsPerformances)
        {
            if (loaded.size() == 1 && (! slotExplicit || ! targetSlot.isBank))
            {
                const int perfIdx = slotExplicit ? targetSlot.index : -1;
                syx = encodePerformance (loaded[0].perf, loaded[0].name, format, perfIdx, deviceId, hardwareSplit);
            }
            else
            {
                if (loaded.size() > 64)
                {
                    std::cerr << "Warning: truncating " << loaded.size() << " performances to 64 slots (P11..P88)\n";
                    loaded.resize (64);
                }
                for (std::size_t i = 0; i < loaded.size(); ++i)
                {
                    const auto pkt = encodePerformance (loaded[i].perf, loaded[i].name, format,
                                                        static_cast<int> (i), deviceId, hardwareSplit);
                    syx.insert (syx.end(), pkt.begin(), pkt.end());
                }
            }
        }
        else if (loaded.size() == 1 && (! slotExplicit || (! targetSlot.isBank && targetSlot.kind != SlotKind::UserPatch) || targetSlot.index >= 0))
        {
            if (slotExplicit && targetSlot.isBank)
            {
                std::vector<std::pair<std::string, Patch>> one { { loaded[0].name, loaded[0].perf.upper } };
                syx = encodeUserBank (one, format, deviceId, hardwareSplit);
            }
            else
            {
                syx = encodePatch (loaded[0].perf.upper, loaded[0].name, format,
                                   targetSlot.kind, std::max (0, targetSlot.index), deviceId, hardwareSplit);
            }
        }
        else
        {
            std::vector<std::pair<std::string, Patch>> patches;
            patches.reserve (std::min<std::size_t> (loaded.size(), kMaxUserPatches));
            if (loaded.size() > kMaxUserPatches)
                std::cerr << "Warning: truncating " << loaded.size() << " patches to 128 bank slots (U:A11..U:B88)\n";
            for (std::size_t i = 0; i < std::min<std::size_t> (loaded.size(), kMaxUserPatches); ++i)
                patches.emplace_back (loaded[i].name, loaded[i].perf.upper);
            syx = encodeUserBank (patches, format, deviceId, hardwareSplit);
        }

        if (output.has_parent_path())
            fs::create_directories (output.parent_path());
        std::ofstream out (output, std::ios::binary);
        if (! out) { std::cerr << "Cannot write " << output.string() << "\n"; return 1; }
        out.write (reinterpret_cast<const char*> (syx.data()), static_cast<std::streamsize> (syx.size()));
        std::cout << "Wrote " << loaded.size() << (exportAsPerformances ? " performance(s) (" : " patch(es) (")
                  << syx.size() << " bytes) to " << output.string() << "\n";
        return 0;
    }

    if (cmd == "to-python")
    {
        std::string category = "Vintage";
        std::string tier = "complex";
        std::string overrideName;
        bool inRoot = false;
        bool dacOverrideSet = false;
        bool dacOverride = true;
        bool lenient = false;
        std::vector<fs::path> inputs;

        for (int i = 2; i < argc; ++i)
        {
            const std::string arg = argv[i];
            if (arg == "--category" && i + 1 < argc) category = argv[++i];
            else if (arg == "--tier" && i + 1 < argc) tier = argv[++i];
            else if (arg == "--name" && i + 1 < argc) overrideName = argv[++i];
            else if (arg == "--in-root") inRoot = true;
            else if (arg == "--dac" && i + 1 < argc)
            {
                const std::string v = argv[++i];
                dacOverride = (v != "off" && v != "0" && v != "false");
                dacOverrideSet = true;
            }
            else if (arg == "--lenient") lenient = true;
            else inputs.emplace_back (arg);
        }
        if (inputs.empty()) { printUsage(); return 1; }

        int emitted = 0;
        for (const fs::path& in : inputs)
        {
            std::string err;
            const auto bytes = readBinaryFile (in, err);
            if (! err.empty()) { std::cerr << err << "\n"; return 1; }
            const std::string ext = in.extension().string();
            if (ext == ".repatch" || ext == ".xml")
            {
                const std::string xml (bytes.begin(), bytes.end());
                Performance perf;
                bool dacOn = true;
                if (! decodePerformanceRepatchXml (xml, perf, dacOn))
                {
                    std::cerr << "No valid Trancera properties in " << in.string() << "\n";
                    return 1;
                }
                if (dacOverrideSet)
                    dacOn = dacOverride;
                const std::string name = (! overrideName.empty() && inputs.size() == 1)
                    ? overrideName
                    : in.stem().string();
                std::cout << buildPythonPresetEntry (category, tier, name, inRoot, perf, dacOn) << "\n";
                ++emitted;
            }
            else
            {
                const ParseResult res = parseStream (bytes.data(), bytes.size(), ! lenient);
                const bool dacOn = dacOverrideSet ? dacOverride : true;
                std::set<std::tuple<SlotKind, int>> covered;
                for (const PerformanceRecord& pr : res.performances)
                {
                    Performance baked = pr.performance;
                    bakeVelocityMatrixToControls (baked.upper);
                    bakeVelocityMatrixToControls (baked.lower);
                    const std::string name = (! overrideName.empty() && inputs.size() == 1 && res.performances.size() == 1 && res.patches.size() <= 2)
                        ? overrideName : pr.name;
                    std::cout << buildPythonPresetEntry (category, tier, name, inRoot, baked, dacOn) << "\n";
                    ++emitted;
                    const SlotKind upKind = pr.slotIndex < 0 ? SlotKind::TempUpper : SlotKind::PerfUpper;
                    const SlotKind loKind = pr.slotIndex < 0 ? SlotKind::TempLower : SlotKind::PerfLower;
                    const int idxMatch = pr.slotIndex < 0 ? 0 : pr.slotIndex;
                    covered.emplace (upKind, idxMatch);
                    covered.emplace (loKind, idxMatch);
                }
                for (PatchRecord rec : res.patches)
                {
                    if (covered.count ({ rec.slotKind, rec.slotIndex }) > 0)
                        continue;
                    bakeVelocityMatrixToControls (rec.patch);
                    Performance single;
                    single.keyMode = KeyMode::Single;
                    single.upper = rec.patch;
                    single.lower = rec.patch;
                    const std::string name = (! overrideName.empty() && inputs.size() == 1 && res.patches.size() == 1)
                        ? overrideName : rec.name;
                    std::cout << buildPythonPresetEntry (category, tier, name, inRoot, single, dacOn) << "\n";
                    ++emitted;
                }
            }
        }
        return emitted > 0 ? 0 : 2;
    }

    printUsage();
    return 1;
}
