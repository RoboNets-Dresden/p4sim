/*
 * Copyright (c) 2026 TU Dresden
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Authors: Mingyu Ma <mingyu.ma@tu-dresden.de>
 */

// The commands follow BMv2 1.15.9: runtime_CLI.py (table, multicast, meter,
// counter and register commands), sswitch_CLI.py and pswitch_CLI.py (mirroring
// and queues), and the Thrift handlers that run their calls
// (src/bm_runtime/Standard_server.cpp, SimplePreLAG_server.cpp, and P4sim's
// p4-core-v1model-thrift.cc and p4-core-psa-thrift.cc). Each Python check comes
// in the CLI's order, with its message. The values cross Thrift as i16, i32 or
// i64 and the handlers convert them to BMv2's types; the loader converts them
// the same way. Where the CLI would end with a Python exception (and skip the
// rest of the file), Parse() hands the file to the CLI.

#include "ns3/p4-flow-table-loader.h"

#include "ns3/log.h"
#include "ns3/p4-core-psa.h"
#include "ns3/p4-core-v1model.h"
#include "ns3/p4-nic-pna.h"
#include "ns3/p4-pifo-tree-scheduler.h"
#include "ns3/p4-switch-core.h"

#include <algorithm>
#include <bm/bm_sim/simple_pre.h>
#include <bm/bm_sim/simple_pre_lag.h>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <json/json.h>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>

NS_LOG_COMPONENT_DEFINE("P4FlowTableLoader");

namespace ns3
{

namespace
{

/// The outcome of parsing a value or a command
enum class Status
{
    OK,          //!< it runs
    ERROR,       //!< the CLI prints an error and goes on with the next line
    UNSUPPORTED, //!< only the CLI can run it (or it ends the CLI)
};

/// A Python int: its sign and magnitude, least significant byte first, without
/// leading zero bytes
struct PyInteger
{
    bool negative{false};           //!< below zero
    std::vector<uint8_t> magnitude; //!< |value|, empty for 0
};

int
DigitValue(char c)
{
    if (c >= '0' && c <= '9')
    {
        return c - '0';
    }
    if (c >= 'a' && c <= 'z')
    {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'Z')
    {
        return c - 'A' + 10;
    }
    return 99;
}

/**
 * Python's int(text, base) for base 0, 2, 8, 10 or 16, on a token without
 * spaces: a sign, for base 0 (and the base itself) the prefix 0x, 0o or 0b,
 * digits with single underscores between them (one may follow the prefix); in
 * base 0, a decimal number with a leading 0 must be all zeros.
 * \return false where Python raises ValueError
 */
bool
ParsePyInt(const std::string& text, int base, PyInteger* value)
{
    size_t i = 0;
    const size_t n = text.size();
    PyInteger v;
    if (i < n && (text[i] == '+' || text[i] == '-'))
    {
        v.negative = (text[i] == '-');
        i++;
    }
    bool prefix = false;
    if (i + 1 < n && text[i] == '0')
    {
        char p = static_cast<char>(std::tolower(static_cast<unsigned char>(text[i + 1])));
        int prefixBase = p == 'x' ? 16 : p == 'o' ? 8 : p == 'b' ? 2 : 0;
        if (prefixBase != 0 && (base == 0 || base == prefixBase))
        {
            base = prefixBase;
            i += 2;
            prefix = true;
        }
    }
    bool zerosOnly = false;
    if (base == 0)
    {
        base = 10;
        zerosOnly = (i < n && text[i] == '0');
    }
    if (prefix && i < n && text[i] == '_')
    {
        i++;
    }
    size_t digits = 0;
    bool underscore = false;
    for (; i < n; i++)
    {
        if (text[i] == '_')
        {
            if (underscore || digits == 0)
            {
                return false;
            }
            underscore = true;
            continue;
        }
        int d = DigitValue(text[i]);
        if (d >= base || (zerosOnly && d != 0))
        {
            return false;
        }
        underscore = false;
        digits++;
        unsigned carry = static_cast<unsigned>(d);
        for (uint8_t& byte : v.magnitude)
        {
            unsigned x = byte * static_cast<unsigned>(base) + carry;
            byte = static_cast<uint8_t>(x & 0xff);
            carry = x >> 8;
        }
        while (carry != 0)
        {
            v.magnitude.push_back(static_cast<uint8_t>(carry & 0xff));
            carry >>= 8;
        }
    }
    if (digits == 0 || underscore)
    {
        return false;
    }
    if (v.magnitude.empty())
    {
        v.negative = false;
    }
    *value = std::move(v);
    return true;
}

/// The value of \p v if it fits a signed integer of \p bits bits (a Thrift i16,
/// i32 or i64); false if Thrift could not send it
bool
FitsThrift(const PyInteger& v, int bits, int64_t* out)
{
    if (v.magnitude.size() > 8)
    {
        return false;
    }
    uint64_t magnitude = 0;
    for (size_t i = v.magnitude.size(); i-- > 0;)
    {
        magnitude = (magnitude << 8) | v.magnitude[i];
    }
    const uint64_t limit = uint64_t{1} << (bits - 1); // |minimum|
    if (v.negative ? magnitude > limit : magnitude >= limit)
    {
        return false;
    }
    *out = v.negative ? static_cast<int64_t>(0 - magnitude) : static_cast<int64_t>(magnitude);
    return true;
}

/// int(text) of Python for an argument that Thrift sends in \p bits bits:
/// ERROR if Python raises, UNSUPPORTED if Thrift cannot send the value
Status
ThriftInt(const std::string& text, int bits, int64_t* out)
{
    PyInteger v;
    if (!ParsePyInt(text, 10, &v))
    {
        return Status::ERROR;
    }
    return FitsThrift(v, bits, out) ? Status::OK : Status::UNSUPPORTED;
}

/**
 * Python's float(text) on a token without spaces: a sign, then inf, infinity
 * or nan in any case, or decimal digits (single underscores between digits)
 * with a point and an exponent. strtod() then rounds as Python does.
 */
bool
ParsePyFloat(const std::string& text, double* value)
{
    size_t i = 0;
    const size_t n = text.size();
    std::string clean;
    double sign = 1;
    if (i < n && (text[i] == '+' || text[i] == '-'))
    {
        sign = (text[i] == '-') ? -1 : 1;
        clean += text[i++];
    }
    std::string word = text.substr(i);
    std::transform(word.begin(), word.end(), word.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    if (word == "inf" || word == "infinity")
    {
        *value = sign * std::numeric_limits<double>::infinity();
        return true;
    }
    if (word == "nan")
    {
        *value = std::numeric_limits<double>::quiet_NaN();
        return true;
    }
    auto isDigit = [&](size_t k) { return k < n && text[k] >= '0' && text[k] <= '9'; };
    auto digitPart = [&]() {
        bool any = false;
        while (i < n)
        {
            if (isDigit(i))
            {
                clean += text[i++];
                any = true;
            }
            else if (text[i] == '_' && any && isDigit(i + 1))
            {
                i++;
            }
            else
            {
                break;
            }
        }
        return any;
    };
    bool integer = digitPart();
    bool fraction = false;
    if (i < n && text[i] == '.')
    {
        clean += text[i++];
        fraction = digitPart();
    }
    if (!integer && !fraction)
    {
        return false;
    }
    if (i < n && (text[i] == 'e' || text[i] == 'E'))
    {
        clean += text[i++];
        if (i < n && (text[i] == '+' || text[i] == '-'))
        {
            clean += text[i++];
        }
        if (!digitPart())
        {
            return false;
        }
    }
    if (i != n)
    {
        return false;
    }
    *value = std::strtod(clean.c_str(), nullptr);
    return true;
}

/// Python's text.split(separator)
std::vector<std::string>
SplitPy(const std::string& text, const std::string& separator)
{
    std::vector<std::string> parts;
    size_t start = 0;
    for (size_t found; (found = text.find(separator, start)) != std::string::npos;)
    {
        parts.push_back(text.substr(start, found - start));
        start = found + separator.size();
    }
    parts.push_back(text.substr(start));
    return parts;
}

/// Python's text.split() for printable ASCII and tabs
std::vector<std::string>
SplitWords(const std::string& text)
{
    std::vector<std::string> words;
    size_t i = 0;
    while (i < text.size())
    {
        while (i < text.size() && (text[i] == ' ' || text[i] == '\t'))
        {
            i++;
        }
        size_t start = i;
        while (i < text.size() && text[i] != ' ' && text[i] != '\t')
        {
            i++;
        }
        if (i > start)
        {
            words.push_back(text.substr(start, i - start));
        }
    }
    return words;
}

/// Python's text.strip() for printable ASCII and tabs
std::string
Strip(const std::string& text)
{
    size_t start = text.find_first_not_of(" \t");
    if (start == std::string::npos)
    {
        return "";
    }
    return text.substr(start, text.find_last_not_of(" \t") - start + 1);
}

/// The CLI's int_to_bytes(): \p bytes big-endian bytes; a negative value gives zeros
Status
IntToBytes(const PyInteger& v, size_t bytes, std::string* out, std::string* message)
{
    if (v.negative || v.magnitude.empty())
    {
        out->assign(bytes, '\0');
        return Status::OK;
    }
    if (v.magnitude.size() > bytes)
    {
        *message = "Parameter is too large";
        return Status::ERROR;
    }
    out->assign(bytes - v.magnitude.size(), '\0');
    for (size_t i = v.magnitude.size(); i-- > 0;)
    {
        out->push_back(static_cast<char>(v.magnitude[i]));
    }
    return Status::OK;
}

/// Bytes of an address whose parts the CLI packs with struct.pack('B'): a part
/// outside 0 to 255 ends the CLI (struct.error)
Status
PackBytes(const std::vector<PyInteger>& parts, std::string* out)
{
    out->clear();
    for (const PyInteger& part : parts)
    {
        if (part.negative || part.magnitude.size() > 1)
        {
            return Status::UNSUPPORTED;
        }
        out->push_back(static_cast<char>(part.magnitude.empty() ? 0 : part.magnitude[0]));
    }
    return Status::OK;
}

/// The CLI's ipv4Addr_to_bytes(), for a value with a '.'
Status
ParseIpv4(const std::string& text, std::string* out, std::string* message)
{
    std::vector<std::string> parts = SplitPy(text, ".");
    std::vector<PyInteger> values(parts.size());
    bool valid = parts.size() == 4;
    for (size_t i = 0; valid && i < parts.size(); i++)
    {
        valid = ParsePyInt(parts[i], 10, &values[i]);
    }
    if (!valid)
    {
        *message = "Invalid IPv4 address";
        return Status::ERROR;
    }
    return PackBytes(values, out);
}

/// The CLI's macAddr_to_bytes(), for a value with a ':'
Status
ParseMac(const std::string& text, std::string* out, std::string* message)
{
    std::vector<std::string> parts = SplitPy(text, ":");
    std::vector<PyInteger> values(parts.size());
    bool valid = parts.size() == 6;
    for (size_t i = 0; valid && i < parts.size(); i++)
    {
        valid = ParsePyInt(parts[i], 16, &values[i]);
    }
    if (!valid)
    {
        *message = "Invalid MAC address";
        return Status::ERROR;
    }
    return PackBytes(values, out);
}

/**
 * The CLI's ipv6Addr_to_bytes(), for a value with a ':': Python's
 * ipaddress.IPv6Address (_ip_int_from_string). A scope ID (%) and an IPv4
 * suffix are left to the CLI.
 */
Status
ParseIpv6(const std::string& text, std::string* out, std::string* message)
{
    *message = "Invalid IPv6 address";
    if (text.find('%') != std::string::npos)
    {
        return Status::UNSUPPORTED;
    }
    std::vector<std::string> parts = SplitPy(text, ":");
    if (parts.size() < 3)
    {
        return Status::ERROR;
    }
    if (parts.back().find('.') != std::string::npos)
    {
        return Status::UNSUPPORTED;
    }
    const size_t hextets = 8;
    if (parts.size() > hextets + 1)
    {
        return Status::ERROR;
    }
    size_t skip = 0; // index of the empty part of '::', 0 = none
    for (size_t i = 1; i + 1 < parts.size(); i++)
    {
        if (parts[i].empty())
        {
            if (skip != 0)
            {
                return Status::ERROR;
            }
            skip = i;
        }
    }
    size_t high = 0;
    size_t low = 0;
    size_t skipped = 0;
    if (skip != 0)
    {
        high = skip;
        low = parts.size() - skip - 1;
        if (parts.front().empty() && --high != 0)
        {
            return Status::ERROR;
        }
        if (parts.back().empty() && --low != 0)
        {
            return Status::ERROR;
        }
        if (high + low >= hextets)
        {
            return Status::ERROR;
        }
        skipped = hextets - (high + low);
    }
    else
    {
        if (parts.size() != hextets || parts.front().empty() || parts.back().empty())
        {
            return Status::ERROR;
        }
        high = parts.size();
    }
    std::vector<uint16_t> words;
    auto hextet = [&](const std::string& part) {
        if (part.empty() || part.size() > 4 ||
            part.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos)
        {
            return false;
        }
        words.push_back(static_cast<uint16_t>(std::strtoul(part.c_str(), nullptr, 16)));
        return true;
    };
    for (size_t i = 0; i < high; i++)
    {
        if (!hextet(parts[i]))
        {
            return Status::ERROR;
        }
    }
    words.insert(words.end(), skipped, 0);
    for (size_t i = parts.size() - low; i < parts.size(); i++)
    {
        if (!hextet(parts[i]))
        {
            return Status::ERROR;
        }
    }
    out->clear();
    for (uint16_t word : words)
    {
        out->push_back(static_cast<char>(word >> 8));
        out->push_back(static_cast<char>(word & 0xff));
    }
    return Status::OK;
}

/**
 * The CLI's parse_param(): a value for a field of \p width bits
 * \param message the UIn_BadParamError text if ERROR
 */
Status
ParseParam(const std::string& text, int width, std::string* out, std::string* message)
{
    if (width == 32 && text.find('.') != std::string::npos)
    {
        return ParseIpv4(text, out, message);
    }
    if (width == 48 && text.find(':') != std::string::npos)
    {
        return ParseMac(text, out, message);
    }
    if (width == 128 && text.find(':') != std::string::npos)
    {
        return ParseIpv6(text, out, message);
    }
    PyInteger v;
    if (!ParsePyInt(text, 0, &v))
    {
        *message = "Invalid input, could not cast to integer, try in hex with 0x prefix";
        return Status::ERROR;
    }
    return IntToBytes(v, static_cast<size_t>((width + 7) / 8), out, message);
}

/// The Thrift names of BMv2's error codes, as the CLI prints them
std::string
CodeName(const std::vector<const char*>& names, int code)
{
    if (code > 0 && static_cast<size_t>(code) < names.size())
    {
        return names[code];
    }
    return std::to_string(code);
}

std::string
TableError(bm::MatchErrorCode code)
{
    static const std::vector<const char*> names = {
        "SUCCESS",
        "TABLE_FULL",
        "INVALID_HANDLE",
        "EXPIRED_HANDLE",
        "COUNTERS_DISABLED",
        "METERS_DISABLED",
        "AGEING_DISABLED",
        "INVALID_TABLE_NAME",
        "INVALID_ACTION_NAME",
        "WRONG_TABLE_TYPE",
        "INVALID_MBR_HANDLE",
        "MBR_STILL_USED",
        "MBR_ALREADY_IN_GRP",
        "MBR_NOT_IN_GRP",
        "INVALID_GRP_HANDLE",
        "GRP_STILL_USED",
        "EMPTY_GRP",
        "DUPLICATE_ENTRY",
        "BAD_MATCH_KEY",
        "INVALID_METER_OPERATION",
        "DEFAULT_ACTION_IS_CONST",
        "DEFAULT_ENTRY_IS_CONST",
        "NO_DEFAULT_ENTRY",
        "INVALID_ACTION_PROFILE_NAME",
        "NO_ACTION_PROFILE_SELECTION",
        "IMMUTABLE_TABLE_ENTRIES",
        "BAD_ACTION_DATA",
        "NO_TABLE_KEY",
        "ERROR",
    };
    return "Invalid table operation (" + CodeName(names, static_cast<int>(code)) + ")";
}

std::string
MeterError(int code)
{
    static const std::vector<const char*> names = {"SUCCESS",
                                                   "INVALID_METER_NAME",
                                                   "INVALID_INDEX",
                                                   "BAD_RATES_LIST",
                                                   "INVALID_INFO_RATE_VALUE",
                                                   "INVALID_BURST_SIZE_VALUE",
                                                   "ERROR"};
    return "Invalid meter operation (" + CodeName(names, code) + ")";
}

std::string
CounterError(int code)
{
    static const std::vector<const char*> names = {"SUCCESS",
                                                   "INVALID_COUNTER_NAME",
                                                   "INVALID_INDEX",
                                                   "ERROR"};
    return "Invalid counter operation (" + CodeName(names, code) + ")";
}

std::string
RegisterError(int code)
{
    static const std::vector<const char*> names = {"SUCCESS",
                                                   "INVALID_REGISTER_NAME",
                                                   "INVALID_INDEX",
                                                   "ERROR"};
    return "Invalid register operation (" + CodeName(names, code) + ")";
}

std::string
PreError(int code)
{
    static const std::vector<const char*> names = {"SUCCESS",
                                                   "TABLE_FULL",
                                                   "INVALID_MGID",
                                                   "INVALID_MGRP_HANDLE",
                                                   "INVALID_L1_HANDLE",
                                                   "ERROR"};
    return "Invalid PRE operation (" + CodeName(names, code) + ")";
}

std::string
ParseVSetError(int code)
{
    static const std::vector<const char*> names = {"SUCCESS", "INVALID_PARSE_VSET_NAME", "ERROR"};
    return "Invalid parser value set operation (" + CodeName(names, code) + ")";
}

std::string
CrcError(int code)
{
    static const std::vector<const char*> names = {"SUCCESS",
                                                   "INVALID_CALCULATION_NAME",
                                                   "WRONG_TYPE_CALCULATION",
                                                   "INVALID_CONFIG"};
    return "Invalid crc operation (" + CodeName(names, code) + ")";
}

/// Python's "%d" % len(...) and str(int)
std::string
Str(size_t n)
{
    return std::to_string(n);
}

} // namespace

// ---------------------------------------------------------------------------
// The P4 program, as the CLI's load_json_str() reads it
// ---------------------------------------------------------------------------

struct P4FlowTableLoader::Program
{
    /// MatchType of runtime_CLI.py
    enum class MatchType
    {
        EXACT,
        LPM,
        TERNARY,
        VALID,
        RANGE,
    };

    /// An action and the widths of its parameters
    struct Action
    {
        std::string name;        //!< full name
        std::vector<int> widths; //!< bits of each parameter
    };

    /// A key field
    struct KeyField
    {
        MatchType type; //!< match kind
        int width;      //!< bits
    };

    /// TableType of runtime_CLI.py
    enum class TableType
    {
        SIMPLE,      //!< the actions are in the table entries
        INDIRECT,    //!< the entries point to members of an action profile
        INDIRECT_WS, //!< also to groups of members (an action selector)
    };

    /// A match table
    struct Table
    {
        std::string name;                       //!< full name
        MatchType type{MatchType::EXACT};       //!< match type of the table
        TableType tableType{TableType::SIMPLE}; //!< simple or indirect
        bool timeout{false};                    //!< support_timeout
        std::vector<KeyField> key;              //!< key fields
        std::set<std::string> actions;          //!< full names of its actions
        std::string profile;                    //!< indirect: the name of its action profile
        int profileSerial{-1};                  //!< indirect: ActionProfile::serial of it
    };

    /// An action profile (ActionProf of runtime_CLI.py)
    struct ActionProfile
    {
        std::string name;              //!< full name
        bool selector{false};          //!< with_selection: it has groups
        std::set<std::string> actions; //!< full names of the actions of its tables
        int serial{-1};                //!< the CLI's object: an index into profileRefs
    };

    /// A meter array (meter_arrays; PSA: also the Meter externs)
    struct Meter
    {
        std::string name;    //!< full name
        bool direct{false};  //!< is_direct
        bool binding{false}; //!< has a table (direct)
        std::string table;   //!< the table of a direct meter
        int rateCount{-1};   //!< rate_count; -1 = none
    };

    /// A counter array
    struct Counter
    {
        std::string name;   //!< full name
        bool direct{false}; //!< is_direct
        std::string table;  //!< the table of a direct counter
    };

    bool usable{true}; //!< the CLI can read the program
    std::map<std::string, Action> actions;
    std::map<std::string, Table> tables;
    std::map<std::string, ActionProfile> profiles;
    std::map<std::string, Meter> meters;
    std::map<std::string, Counter> counters;
    std::set<std::string> registers;
    /// The tables of each ActionProf object of the CLI (ref_cnt), by ActionProfile::serial.
    /// A profile that a later pipeline (or, in the old JSON format, a later table)
    /// gives again is a new object; the tables of the old one keep it.
    std::vector<int> profileRefs;
    /// Parser value sets: the compressed bit width (-1 if it is no integer)
    std::map<std::string, int> parseVsets;
    /// Custom CRC calculations (CUSTOM_CRC_CALCS): their width, 16 or 32
    std::map<std::string, int> crcCalcs;

    /// A unique suffix (or the full name) -> the full name, for one kind of resource
    using Suffixes = std::unordered_map<std::string, std::string>;
    Suffixes tableSuffixes;
    Suffixes profileSuffixes;
    Suffixes actionSuffixes;
    Suffixes meterSuffixes;
    Suffixes counterSuffixes;
    Suffixes registerSuffixes;
    Suffixes parseVsetSuffixes;

    /// A new ActionProf object of the CLI
    ActionProfile NewProfile(const std::string& name, bool selector)
    {
        profileRefs.push_back(0);
        return {name, selector, {}, static_cast<int>(profileRefs.size()) - 1};
    }

    /// Fill \p suffixes from the full names: the CLI accepts every suffix of
    /// dot-separated parts that only one resource of the kind has
    static void BuildSuffixes(const std::vector<std::string>& names, Suffixes* suffixes)
    {
        std::unordered_map<std::string, int> count;
        for (const std::string& name : names)
        {
            size_t start = name.size();
            while (true)
            {
                size_t dot = (start == 0) ? std::string::npos : name.rfind('.', start - 1);
                start = (dot == std::string::npos) ? 0 : dot + 1;
                std::string suffix = name.substr(start);
                (*suffixes)[suffix] = name;
                count[suffix]++;
                if (start == 0)
                {
                    break;
                }
                start = dot;
            }
        }
        for (const auto& [suffix, n] : count)
        {
            if (n > 1)
            {
                suffixes->erase(suffix);
            }
        }
    }

    /// The full name for a name given in a command, or empty
    static std::string Lookup(const Suffixes& suffixes, const std::string& name)
    {
        auto it = suffixes.find(name);
        return it == suffixes.end() ? "" : it->second;
    }

    static bool MatchTypeFrom(const Json::Value& value, MatchType* type)
    {
        static const std::map<std::string, MatchType> types = {{"exact", MatchType::EXACT},
                                                               {"lpm", MatchType::LPM},
                                                               {"ternary", MatchType::TERNARY},
                                                               {"valid", MatchType::VALID},
                                                               {"range", MatchType::RANGE}};
        auto it = value.isString() ? types.find(value.asString()) : types.end();
        if (it == types.end())
        {
            return false;
        }
        *type = it->second;
        return true;
    }

    /// Read \p json; usable stays true only if load_json_str() would succeed
    void Read(const std::string& json, Cli cli);
};

void
P4FlowTableLoader::Program::Read(const std::string& json, Cli cli)
{
    Json::Value root;
    Json::CharReaderBuilder builder;
    std::string errors;
    std::istringstream in(json);
    usable = Json::parseFromStream(builder, in, &root, &errors) && root.isObject();
    if (!usable)
    {
        return;
    }
    auto list = [&](const Json::Value& object, const char* key) -> const Json::Value& {
        static const Json::Value empty(Json::arrayValue);
        if (!object.isMember(key))
        {
            return empty;
        }
        if (!object[key].isArray())
        {
            usable = false;
            return empty;
        }
        return object[key];
    };
    auto has = [&](const Json::Value& object, std::initializer_list<const char*> keys) {
        for (const char* key : keys)
        {
            if (!object.isObject() || !object.isMember(key))
            {
                usable = false;
                return false;
            }
        }
        return true;
    };

    for (const Json::Value& a : list(root, "actions"))
    {
        if (!has(a, {"name", "id", "runtime_data"}) || !a["runtime_data"].isArray())
        {
            usable = false;
            return;
        }
        Action action{a["name"].asString(), {}};
        for (const Json::Value& p : a["runtime_data"])
        {
            if (!has(p, {"name", "bitwidth"}) || !p["bitwidth"].isInt())
            {
                usable = false;
                return;
            }
            action.widths.push_back(p["bitwidth"].asInt());
        }
        actions[action.name] = action;
    }

    // The width of a header field, as get_header_type() and get_field_bitwidth()
    auto fieldWidth = [&](const std::string& header, const std::string& field, int* width) {
        for (const Json::Value& h : list(root, "headers"))
        {
            if (h["name"].asString() != header)
            {
                continue;
            }
            for (const Json::Value& t : list(root, "header_types"))
            {
                if (t["name"].asString() != h["header_type"].asString())
                {
                    continue;
                }
                for (const Json::Value& f : t["fields"])
                {
                    if (f.isArray() && f.size() >= 2 && f[0].asString() == field)
                    {
                        if (!f[1].isInt())
                        {
                            return false;
                        }
                        *width = f[1].asInt();
                        return true;
                    }
                }
                return false;
            }
            return false;
        }
        return false;
    };

    for (const Json::Value& pipeline : list(root, "pipelines"))
    {
        // An action profile of the same name as an earlier one replaces it
        for (const Json::Value& p : list(pipeline, "action_profiles"))
        {
            if (!has(p, {"name", "id"}))
            {
                return;
            }
            profiles[p["name"].asString()] =
                NewProfile(p["name"].asString(), p.isMember("selector"));
        }
        if (!has(pipeline, {"tables"}))
        {
            return;
        }
        for (const Json::Value& t : list(pipeline, "tables"))
        {
            if (!has(t, {"name", "id", "match_type", "type", "support_timeout", "actions", "key"}))
            {
                return;
            }
            Table table;
            table.name = t["name"].asString();
            std::string type = t["type"].asString();
            if (!MatchTypeFrom(t["match_type"], &table.type) ||
                (type != "simple" && type != "indirect" && type != "indirect_ws"))
            {
                usable = false;
                return;
            }
            table.tableType = type == "simple"     ? TableType::SIMPLE
                              : type == "indirect" ? TableType::INDIRECT
                                                   : TableType::INDIRECT_WS;
            table.timeout = t["support_timeout"].asBool();
            for (const Json::Value& name : t["actions"])
            {
                if (actions.count(name.asString()) == 0)
                {
                    usable = false;
                    return;
                }
                table.actions.insert(name.asString());
            }
            if (table.tableType != TableType::SIMPLE)
            {
                // The table's action profile gets its actions; in the old JSON
                // format the table names a profile of its own
                ActionProfile* profile = nullptr;
                if (t.isMember("action_profile"))
                {
                    auto it = profiles.find(t["action_profile"].asString());
                    profile = (it == profiles.end()) ? nullptr : &it->second;
                }
                else if (t.isMember("act_prof_name"))
                {
                    std::string name = t["act_prof_name"].asString();
                    profile = &profiles[name];
                    *profile = NewProfile(name, t.isMember("selector"));
                }
                if (!profile)
                {
                    usable = false;
                    return;
                }
                profile->actions.insert(table.actions.begin(), table.actions.end());
                profileRefs[profile->serial]++;
                table.profile = profile->name;
                table.profileSerial = profile->serial;
            }
            for (const Json::Value& k : t["key"])
            {
                KeyField field{MatchType::EXACT, 1};
                if (!has(k, {"target", "match_type"}) ||
                    !MatchTypeFrom(k["match_type"], &field.type))
                {
                    usable = false;
                    return;
                }
                const Json::Value& target = k["target"];
                if (field.type == MatchType::VALID)
                {
                    usable = usable && target.isString();
                }
                else if (!target.isArray() || target.size() < 2)
                {
                    usable = false;
                }
                else if (target[1].asString() != "$valid$" &&
                         !fieldWidth(target[0].asString(), target[1].asString(), &field.width))
                {
                    usable = false;
                }
                if (!usable)
                {
                    return;
                }
                table.key.push_back(field);
            }
            tables[table.name] = table;
        }
    }

    for (const Json::Value& m : list(root, "meter_arrays"))
    {
        if (!has(m, {"name", "id", "type", "rate_count"}))
        {
            return;
        }
        Meter meter;
        meter.name = m["name"].asString();
        meter.direct = m.isMember("is_direct") && m["is_direct"].asBool();
        if (meter.direct)
        {
            if (!has(m, {"binding"}))
            {
                return;
            }
            meter.binding = true;
            meter.table = m["binding"].asString();
        }
        else if (!has(m, {"size"}))
        {
            return;
        }
        std::string type = m["type"].asString();
        if ((type != "packets" && type != "bytes") || !m["rate_count"].isInt())
        {
            usable = false;
            return;
        }
        meter.rateCount = m["rate_count"].asInt();
        meters[meter.name] = meter;
    }
    for (const Json::Value& c : list(root, "counter_arrays"))
    {
        if (!has(c, {"name", "id", "is_direct"}))
        {
            return;
        }
        Counter counter;
        counter.name = c["name"].asString();
        counter.direct = c["is_direct"].asBool();
        if (!has(c, {counter.direct ? "binding" : "size"}))
        {
            return;
        }
        counter.table = counter.direct ? c["binding"].asString() : "";
        counters[counter.name] = counter;
    }
    for (const Json::Value& r : list(root, "register_arrays"))
    {
        if (!has(r, {"name", "id", "size", "bitwidth"}))
        {
            return;
        }
        registers.insert(r["name"].asString());
    }
    for (const Json::Value& c : list(root, "calculations"))
    {
        if (!has(c, {"name", "algo"}))
        {
            return;
        }
        // A name that is no string never matches a name in a command
        const Json::Value& algo = c["algo"];
        if (c["name"].isString() && algo.isString() &&
            (algo.asString() == "crc16_custom" || algo.asString() == "crc32_custom"))
        {
            crcCalcs[c["name"].asString()] = algo.asString() == "crc16_custom" ? 16 : 32;
        }
    }
    for (const Json::Value& v : list(root, "parse_vsets"))
    {
        if (!has(v, {"name", "id", "compressed_bitwidth"}))
        {
            return;
        }
        const Json::Value& width = v["compressed_bitwidth"];
        parseVsets[v["name"].asString()] = width.isInt() ? width.asInt() : -1;
    }
    if (cli == Cli::PSA_SWITCH)
    {
        // load_json_psa(): the Meter externs are meter arrays too
        for (const Json::Value& e : list(root, "extern_instances"))
        {
            if (!has(e, {"type"}) || e["type"].asString() != "Meter")
            {
                if (!usable)
                {
                    return;
                }
                continue;
            }
            if (!has(e, {"name", "id"}))
            {
                return;
            }
            Meter meter;
            meter.name = e["name"].asString();
            for (const Json::Value& attribute : e["attribute_values"])
            {
                const Json::Value& value = attribute["value"];
                std::string name = attribute["name"].asString();
                if (name == "is_direct")
                {
                    // value == True in Python: true or 1
                    meter.direct = (value.isBool() && value.asBool()) ||
                                   (value.isIntegral() && !value.isBool() && value.asInt64() == 1);
                }
                else if (name == "rate_count")
                {
                    meter.rateCount = value.isInt() ? value.asInt() : -1;
                }
            }
            meters[meter.name] = meter;
        }
    }

    std::vector<std::string> names;
    auto build = [&](const auto& map, Suffixes* suffixes) {
        names.clear();
        for (const auto& entry : map)
        {
            names.push_back(entry.first);
        }
        BuildSuffixes(names, suffixes);
    };
    build(tables, &tableSuffixes);
    build(profiles, &profileSuffixes);
    build(actions, &actionSuffixes);
    build(meters, &meterSuffixes);
    build(counters, &counterSuffixes);
    build(parseVsets, &parseVsetSuffixes);
    names.assign(registers.begin(), registers.end());
    BuildSuffixes(names, &registerSuffixes);
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

struct P4FlowTableLoader::Command
{
    /// What the command does
    enum class Op
    {
        ERROR, //!< nothing: the CLI prints an error
        TABLE_ADD,
        TABLE_SET_DEFAULT,
        TABLE_SET_TIMEOUT,
        TABLE_MODIFY,
        TABLE_DELETE,
        TABLE_CLEAR,
        TABLE_RESET_DEFAULT,
        ACT_PROF_ADD_MEMBER,
        ACT_PROF_DELETE_MEMBER,
        ACT_PROF_MODIFY_MEMBER,
        ACT_PROF_CREATE_GROUP,
        ACT_PROF_DELETE_GROUP,
        ACT_PROF_ADD_MEMBER_TO_GROUP,
        ACT_PROF_REMOVE_MEMBER_FROM_GROUP,
        INDIRECT_ADD,
        INDIRECT_WS_ADD,
        INDIRECT_DELETE,
        INDIRECT_SET_DEFAULT_MEMBER,
        INDIRECT_WS_SET_DEFAULT_GROUP,
        INDIRECT_RESET_DEFAULT,
        MC_MGRP_CREATE,
        MC_MGRP_DESTROY,
        MC_NODE_CREATE,
        MC_NODE_UPDATE,
        MC_NODE_ASSOCIATE,
        MC_NODE_DISSOCIATE,
        MC_NODE_DESTROY,
        MC_SET_LAG_MEMBERSHIP,
        MIRRORING_ADD,
        MIRRORING_ADD_MC,
        MIRRORING_DELETE,
        QUEUE_DEPTH,
        QUEUE_RATE,
        METER_ARRAY_SET_RATES,
        METER_SET_RATES,
        TABLE_METER_SET_RATES,
        REGISTER_WRITE,
        REGISTER_RESET,
        COUNTER_WRITE,
        TABLE_COUNTER_WRITE,
        COUNTER_RESET,
        TABLE_COUNTER_RESET,
        RESET_STATE,
        PVS_ADD,
        PVS_REMOVE,
        PVS_CLEAR,
        CRC16_PARAMETERS,
        CRC32_PARAMETERS,
        NODE_RATES,  //!< P4sim's own: set_node_rate
        NODE_LIMITS, //!< P4sim's own: set_node_limit
        // The commands that only read and print: the CLI's output is not kept,
        // only its errors, so the loader makes the calls that can fail
        NONE, //!< nothing that can fail: the CLI only prints
        TABLE_NUM_ENTRIES,
        TABLE_DUMP,
        TABLE_GET_ENTRY,
        TABLE_GET_ENTRY_FROM_KEY,
        ACT_PROF_GET_MEMBER,
        ACT_PROF_GET_GROUP,
        COUNTER_READ,
        TABLE_COUNTER_READ,
        REGISTER_READ,
        REGISTER_READ_ALL,
        METER_GET_RATES,
        TABLE_METER_GET_RATES,
        MIRRORING_GET,
        PVS_GET,
    };

    Line line;                          //!< its line
    Op op{Op::ERROR};                   //!< what it does
    std::string error;                  //!< ERROR: the CLI's message
    std::string name;                   //!< the table, action profile, meter, counter or register
    std::string action;                 //!< the action
    std::vector<bm::MatchKeyParam> key; //!< the match key
    std::vector<std::string> data;      //!< the action data, a byte string per parameter;
                                        //!< pvs_add, pvs_remove: the value
    std::vector<int64_t> numbers;       //!< the numbers that the Thrift call carries
    std::string ports;                  //!< mc_*: the port map, as the CLI sends it
    std::string lags;                   //!< mc_node_create, mc_node_update: the LAG map
    std::vector<bm::Meter::rate_config_t> rates; //!< meter rates
};

namespace
{

using Program = P4FlowTableLoader::Program;
using Command = P4FlowTableLoader::Command;
using Op = P4FlowTableLoader::Command::Op;

/// Parses one command line, as the CLI's RuntimeAPI (cmd.Cmd) does
class LineParser
{
  public:
    LineParser(const Program& program, const P4FlowTableLoader::Target& target, Command* command)
        : m_program(program),
          m_target(target),
          m_command(command)
    {
    }

    /// Parse \p text; UNSUPPORTED sets \p why
    Status Parse(const std::string& text, std::string* name, std::string* why);

  private:
    /// An error that the CLI prints, continuing with the next line
    Status Fail(const std::string& error)
    {
        m_command->op = Op::ERROR;
        m_command->error = error;
        return Status::ERROR;
    }

    /// UIn_Error
    Status Error(const std::string& info)
    {
        return Fail("Error: " + info);
    }

    /// Only the CLI can run this line
    Status Unsupported(const std::string& why)
    {
        m_why = why;
        return Status::UNSUPPORTED;
    }

    /// at_least_n_args()
    bool AtLeast(size_t n)
    {
        if (m_args.size() < n)
        {
            Error("Insufficient number of args");
            return false;
        }
        return true;
    }

    /// exactly_n_args()
    bool Exactly(size_t n)
    {
        if (m_args.size() != n)
        {
            Error("Wrong number of args, expected " + Str(n) + " but got " + Str(m_args.size()));
            return false;
        }
        return true;
    }

    /// An integer that the CLI reads with int() and sends in \p bits bits; on
    /// ERROR it prints UIn_Error(\p message)
    Status Int(const std::string& text, int bits, const std::string& message)
    {
        int64_t value = 0;
        Status s = ThriftInt(text, bits, &value);
        if (s == Status::ERROR)
        {
            return Error(message);
        }
        if (s == Status::UNSUPPORTED)
        {
            return Unsupported("the number " + text + " does not fit the CLI's Thrift call");
        }
        m_command->numbers.push_back(value);
        return Status::OK;
    }

    /// parse_int() of sswitch_CLI.py and pswitch_CLI.py
    Status ParseInt(const std::string& text, const std::string& what, int bits)
    {
        return Int(text, bits, "Bad format for " + what + ", expected integer");
    }

    /// The table of a command (get_res()), or nullptr after an error
    const Program::Table* GetTable(const std::string& name)
    {
        std::string full = Program::Lookup(m_program.tableSuffixes, name);
        if (full.empty())
        {
            Error("Invalid table name (" + name + ")");
            return nullptr;
        }
        return &m_program.tables.at(full);
    }

    /// Table.get_action() and ActionProf.get_action(): an action of \p owner, or nullptr
    template <typename T>
    const Program::Action* GetAction(const T& owner, const std::string& name) const
    {
        std::string full = Program::Lookup(m_program.actionSuffixes, name);
        if (full.empty() || owner.actions.count(full) == 0)
        {
            return nullptr;
        }
        return &m_program.actions.at(full);
    }

    /// The action profile of a command (get_res()), or nullptr after an error
    const Program::ActionProfile* GetProfile(const std::string& name)
    {
        std::string full = Program::Lookup(m_program.profileSuffixes, name);
        if (full.empty())
        {
            Error("Invalid action profile name (" + name + ")");
            return nullptr;
        }
        return &m_program.profiles.at(full);
    }

    /// check_indirect(), or check_indirect_ws() if \p ws
    Status CheckIndirect(const Program::Table& table, bool ws)
    {
        if (ws ? table.tableType != Program::TableType::INDIRECT_WS
               : table.tableType == Program::TableType::SIMPLE)
        {
            return Error(ws ? "Cannot run this command on non-indirect table, or on indirect "
                              "table with no selector"
                            : "Cannot run this command on non-indirect table");
        }
        return Status::OK;
    }

    /// check_act_prof_ws()
    Status CheckSelector(const Program::ActionProfile& profile)
    {
        if (!profile.selector)
        {
            return Error("Cannot run this command on an action profile without selector");
        }
        return Status::OK;
    }

    /// RuntimeAPI.parse_runtime_data(): the number of parameters, then their values
    Status ParseActionData(const Program::Action& action, size_t first)
    {
        const size_t count = m_args.size() - first;
        if (count != action.widths.size())
        {
            return Error("Action " + action.name + " needs " + Str(action.widths.size()) +
                         " parameters");
        }
        return ParseRuntimeData(action, first, count);
    }

    Status ParseRuntimeData(const Program::Action& action, size_t first, size_t count);
    Status ParseMatchKey(const Program::Table& table, size_t first);
    Status ParseKeyValue(const std::string& text, int width, std::string* out);
    Status ParseRates(size_t first);
    Status ParsePortMap(size_t first, size_t end, const std::string& description, std::string* map);
    Status ParsePortsAndLags();

    Status TableAdd();
    Status TableSetDefault();
    Status TableSetTimeout();
    Status TableModify();
    Status TableDelete();
    Status TableClear();
    Status TableResetDefault();
    Status ActProfCreateMember();
    Status ActProfDeleteMember();
    Status ActProfModifyMember();
    Status ActProfCreateGroup();
    Status ActProfDeleteGroup();
    Status ActProfGroupMember(bool add);

    Status ActProfAddToGroup()
    {
        return ActProfGroupMember(true);
    }

    Status ActProfRemoveFromGroup()
    {
        return ActProfGroupMember(false);
    }

    Status IndirectAdd(bool ws);
    Status IndirectDelete();
    Status IndirectSetDefault(bool ws);
    Status IndirectResetDefault();
    Status McMgrpCreate();
    Status McMgrpDestroy();
    Status McNodeCreate();
    Status McNodeUpdate();
    Status McNodeAssociate();
    Status McNodeDissociate();
    Status McNodeDestroy();
    Status McSetLagMembership();
    Status MirroringAdd(bool multicast);
    Status MirroringDelete();
    Status SetQueue(bool rate);
    Status NodeSettings(Op op);
    Status MeterArraySetRates();
    Status MeterSetRates();
    Status RegisterWrite();
    Status RegisterReset();
    Status CounterWrite();
    Status CounterReset();
    Status ResetState();
    Status ParseVset(Op op);
    Status SetCrcParameters(int width);
    Status Deprecated(Status (LineParser::*substitute)(), bool selector, bool strict);

    // Commands that only read and print
    Status NoArguments();
    Status TableInfo();
    Status TableNumEntries();
    Status TableDump();
    Status TableDumpEntry();
    Status TableDumpEntryFromKey();
    Status ActProfDump();
    Status ActProfDumpMember();
    Status ActProfDumpGroup();
    Status CounterRead();
    Status RegisterRead();
    Status MeterGetRates();
    Status MirroringGet();
    Status SwitchTime();

    /// Only print, nothing that can fail
    Status Prints()
    {
        m_command->op = Op::NONE;
        return Status::OK;
    }

    const Program& m_program;                  //!< the P4 program
    const P4FlowTableLoader::Target& m_target; //!< the switch
    Command* m_command;                        //!< the command being parsed
    std::vector<std::string> m_args;           //!< its arguments (line.split())
    std::string m_why;                         //!< why only the CLI can run it
};

Status
LineParser::Parse(const std::string& text, std::string* name, std::string* why)
{
    for (char c : text)
    {
        if ((c < 0x20 && c != '\t') || c > 0x7e)
        {
            *name = "the line";
            *why = "it holds characters other than printable ASCII";
            return Status::UNSUPPORTED;
        }
    }
    // cmd.Cmd.parseline(): the command is the leading identifier characters
    std::string line = Strip(text);
    size_t i = 0;
    while (i < line.size() && (std::isalnum(static_cast<unsigned char>(line[i])) || line[i] == '_'))
    {
        i++;
    }
    std::string cmd = line.substr(0, i);
    m_args = SplitWords(Strip(line.substr(i)));
    *name = cmd.empty() ? line : cmd;
    for (const std::string& arg : m_args)
    {
        // Python's int() refuses decimal numbers of more than 4300 digits
        if (arg.size() > 4000)
        {
            *why = "it has an argument of more than 4000 characters";
            return Status::UNSUPPORTED;
        }
    }

    // cmd.Cmd: "?" and "!" stand for help and shell
    if (!line.empty() && (line[0] == '?' || line[0] == '!'))
    {
        *why = "only the CLI runs help and shell commands";
        return Status::UNSUPPORTED;
    }
    // cmd.Cmd.default(): the CLI has no do_<command>
    static const std::set<std::string> runtimeCommands = {
        // runtime_CLI.py (RuntimeAPI), and help of cmd.Cmd
        "act_prof_add_member_to_group",
        "act_prof_create_group",
        "act_prof_create_member",
        "act_prof_delete_group",
        "act_prof_delete_member",
        "act_prof_dump",
        "act_prof_dump_group",
        "act_prof_dump_member",
        "act_prof_modify_member",
        "act_prof_remove_member_from_group",
        "counter_read",
        "counter_reset",
        "counter_write",
        "EOF",
        "greet",
        "help",
        "load_new_config_file",
        "mc_dump",
        "mc_mgrp_create",
        "mc_mgrp_destroy",
        "mc_node_associate",
        "mc_node_create",
        "mc_node_destroy",
        "mc_node_dissociate",
        "mc_node_update",
        "mc_set_lag_membership",
        "meter_array_set_rates",
        "meter_get_rates",
        "meter_set_rates",
        "port_add",
        "port_remove",
        "pvs_add",
        "pvs_clear",
        "pvs_get",
        "pvs_remove",
        "register_read",
        "register_reset",
        "register_write",
        "reset_state",
        "serialize_state",
        "set_crc16_parameters",
        "set_crc32_parameters",
        "set_toeplitz_hash_key",
        "shell",
        "show_actions",
        "show_ports",
        "show_pvs",
        "show_tables",
        "swap_configs",
        "switch_info",
        "table_add",
        "table_clear",
        "table_delete",
        "table_dump",
        "table_dump_entry",
        "table_dump_entry_from_key",
        "table_dump_group",
        "table_dump_member",
        "table_indirect_add",
        "table_indirect_add_member_to_group",
        "table_indirect_add_with_group",
        "table_indirect_create_group",
        "table_indirect_create_member",
        "table_indirect_delete",
        "table_indirect_delete_group",
        "table_indirect_delete_member",
        "table_indirect_modify_member",
        "table_indirect_remove_member_from_group",
        "table_indirect_reset_default",
        "table_indirect_set_default",
        "table_indirect_set_default_with_group",
        "table_info",
        "table_modify",
        "table_num_entries",
        "table_reset_default",
        "table_set_default",
        "table_set_timeout",
        "table_show_actions",
        "write_config_to_file",
    };
    // sswitch_CLI.py and pswitch_CLI.py add these; bm_CLI does not have them
    static const std::set<std::string> serviceCommands = {"get_time_elapsed",
                                                          "get_time_since_epoch",
                                                          "mirroring_add",
                                                          "mirroring_add_mc",
                                                          "mirroring_delete",
                                                          "mirroring_get",
                                                          "set_queue_depth",
                                                          "set_queue_rate"};
    // P4sim's own commands, which no runtime CLI has: the buckets and limits of
    // a PIFO tree (P4PifoTreeScheduler::SetNodeRates() and SetNodeLimits())
    if (cmd == "set_node_rate" || cmd == "set_node_limit")
    {
        return NodeSettings(cmd == "set_node_rate" ? Op::NODE_RATES : Op::NODE_LIMITS);
    }
    if (runtimeCommands.count(cmd) == 0 &&
        (m_target.cli == P4FlowTableLoader::Cli::BM || serviceCommands.count(cmd) == 0))
    {
        return Fail("*** Unknown syntax: " + line);
    }

    using Handler = std::function<Status(LineParser&)>;
    static const std::map<std::string, Handler> commands = {
        {"table_add", &LineParser::TableAdd},
        {"table_set_default", &LineParser::TableSetDefault},
        {"table_set_timeout", &LineParser::TableSetTimeout},
        {"table_modify", &LineParser::TableModify},
        {"table_delete", &LineParser::TableDelete},
        {"table_clear", &LineParser::TableClear},
        {"table_reset_default", &LineParser::TableResetDefault},
        {"act_prof_create_member", &LineParser::ActProfCreateMember},
        {"act_prof_delete_member", &LineParser::ActProfDeleteMember},
        {"act_prof_modify_member", &LineParser::ActProfModifyMember},
        {"act_prof_create_group", &LineParser::ActProfCreateGroup},
        {"act_prof_delete_group", &LineParser::ActProfDeleteGroup},
        {"table_indirect_delete", &LineParser::IndirectDelete},
        {"table_indirect_reset_default", &LineParser::IndirectResetDefault},
        {"mc_mgrp_create", &LineParser::McMgrpCreate},
        {"mc_mgrp_destroy", &LineParser::McMgrpDestroy},
        {"mc_node_create", &LineParser::McNodeCreate},
        {"mc_node_update", &LineParser::McNodeUpdate},
        {"mc_node_associate", &LineParser::McNodeAssociate},
        {"mc_node_dissociate", &LineParser::McNodeDissociate},
        {"mc_node_destroy", &LineParser::McNodeDestroy},
        {"mc_set_lag_membership", &LineParser::McSetLagMembership},
        {"mirroring_delete", &LineParser::MirroringDelete},
        {"meter_array_set_rates", &LineParser::MeterArraySetRates},
        {"meter_set_rates", &LineParser::MeterSetRates},
        {"register_write", &LineParser::RegisterWrite},
        {"register_reset", &LineParser::RegisterReset},
        {"counter_write", &LineParser::CounterWrite},
        {"counter_reset", &LineParser::CounterReset},
        {"act_prof_add_member_to_group", [](LineParser& p) { return p.ActProfGroupMember(true); }},
        {"act_prof_remove_member_from_group",
         [](LineParser& p) { return p.ActProfGroupMember(false); }},
        {"table_indirect_add", [](LineParser& p) { return p.IndirectAdd(false); }},
        {"table_indirect_add_with_group", [](LineParser& p) { return p.IndirectAdd(true); }},
        {"table_indirect_set_default", [](LineParser& p) { return p.IndirectSetDefault(false); }},
        {"table_indirect_set_default_with_group",
         [](LineParser& p) { return p.IndirectSetDefault(true); }},
        {"mirroring_add", [](LineParser& p) { return p.MirroringAdd(false); }},
        {"mirroring_add_mc", [](LineParser& p) { return p.MirroringAdd(true); }},
        {"set_queue_depth", [](LineParser& p) { return p.SetQueue(false); }},
        {"set_queue_rate", [](LineParser& p) { return p.SetQueue(true); }},
        {"reset_state", &LineParser::ResetState},
        {"pvs_add", [](LineParser& p) { return p.ParseVset(Op::PVS_ADD); }},
        {"pvs_remove", [](LineParser& p) { return p.ParseVset(Op::PVS_REMOVE); }},
        {"pvs_get", [](LineParser& p) { return p.ParseVset(Op::PVS_GET); }},
        {"pvs_clear", [](LineParser& p) { return p.ParseVset(Op::PVS_CLEAR); }},
        {"set_crc16_parameters", [](LineParser& p) { return p.SetCrcParameters(16); }},
        {"set_crc32_parameters", [](LineParser& p) { return p.SetCrcParameters(32); }},
        // The deprecated forms with a table instead of its action profile
        {"table_indirect_create_member",
         [](LineParser& p) { return p.Deprecated(&LineParser::ActProfCreateMember, false, true); }},
        {"table_indirect_delete_member",
         [](LineParser& p) { return p.Deprecated(&LineParser::ActProfDeleteMember, false, true); }},
        {"table_indirect_modify_member",
         [](LineParser& p) { return p.Deprecated(&LineParser::ActProfModifyMember, false, true); }},
        {"table_indirect_create_group",
         [](LineParser& p) { return p.Deprecated(&LineParser::ActProfCreateGroup, true, true); }},
        {"table_indirect_delete_group",
         [](LineParser& p) { return p.Deprecated(&LineParser::ActProfDeleteGroup, true, true); }},
        {"table_indirect_add_member_to_group",
         [](LineParser& p) { return p.Deprecated(&LineParser::ActProfAddToGroup, true, true); }},
        {"table_indirect_remove_member_from_group",
         [](LineParser& p) {
             return p.Deprecated(&LineParser::ActProfRemoveFromGroup, true, true);
         }},
        {"table_dump_member",
         [](LineParser& p) { return p.Deprecated(&LineParser::ActProfDumpMember, false, false); }},
        {"table_dump_group",
         [](LineParser& p) { return p.Deprecated(&LineParser::ActProfDumpGroup, false, false); }},
        // Commands that only read and print
        {"greet", &LineParser::Prints},
        {"show_tables", &LineParser::NoArguments},
        {"show_actions", &LineParser::NoArguments},
        {"show_pvs", &LineParser::NoArguments},
        {"show_ports", &LineParser::NoArguments},
        {"switch_info", &LineParser::NoArguments},
        {"table_show_actions", &LineParser::TableInfo},
        {"table_info", &LineParser::TableInfo},
        {"table_num_entries", &LineParser::TableNumEntries},
        {"table_dump", &LineParser::TableDump},
        {"table_dump_entry", &LineParser::TableDumpEntry},
        {"table_dump_entry_from_key", &LineParser::TableDumpEntryFromKey},
        {"act_prof_dump", &LineParser::ActProfDump},
        {"act_prof_dump_member", &LineParser::ActProfDumpMember},
        {"act_prof_dump_group", &LineParser::ActProfDumpGroup},
        {"counter_read", &LineParser::CounterRead},
        {"register_read", &LineParser::RegisterRead},
        {"meter_get_rates", &LineParser::MeterGetRates},
        {"mirroring_get", &LineParser::MirroringGet},
        {"get_time_elapsed", &LineParser::SwitchTime},
        {"get_time_since_epoch", &LineParser::SwitchTime},
    };
    Status status = Status::UNSUPPORTED;
    m_why = "it is not supported in the process";
    auto it = commands.find(cmd);
    if (it != commands.end())
    {
        status = it->second(*this);
    }
    if (status == Status::UNSUPPORTED)
    {
        *why = m_why;
    }
    return status;
}

Status
LineParser::ParseKeyValue(const std::string& text, int width, std::string* out)
{
    std::string message;
    Status s = ParseParam(text, width, out, &message);
    if (s == Status::ERROR)
    {
        return Fail("Invalid match key: Error while parsing " + text + " - " + message);
    }
    if (s == Status::UNSUPPORTED)
    {
        return Unsupported("the value " + text + " ends the CLI");
    }
    return Status::OK;
}

/// parse_runtime_data(): the action data in m_args[first, first + count)
Status
LineParser::ParseRuntimeData(const Program::Action& action, size_t first, size_t count)
{
    for (size_t i = 0; i < count; i++)
    {
        const std::string& text = m_args[first + i];
        std::string bytes;
        std::string message;
        Status s = ParseParam(text, action.widths[i], &bytes, &message);
        if (s == Status::ERROR)
        {
            return Fail("Invalid runtime data: Error while parsing " + text + " - " + message);
        }
        if (s == Status::UNSUPPORTED)
        {
            return Unsupported("the value " + text + " ends the CLI");
        }
        m_command->data.push_back(std::move(bytes));
    }
    return Status::OK;
}

/// parse_match_key(): the key fields from m_args[first]
Status
LineParser::ParseMatchKey(const Program::Table& table, size_t first)
{
    using Type = bm::MatchKeyParam::Type;
    for (size_t i = 0; i < table.key.size(); i++)
    {
        const std::string& field = m_args[first + i];
        const int width = table.key[i].width;
        std::string key;
        std::string mask;
        Status s = Status::OK;
        switch (table.key[i].type)
        {
        case Program::MatchType::EXACT:
            if ((s = ParseKeyValue(field, width, &key)) == Status::OK)
            {
                m_command->key.emplace_back(Type::EXACT, key);
            }
            break;
        case Program::MatchType::LPM: {
            std::vector<std::string> parts = SplitPy(field, "/");
            if (parts.size() != 2)
            {
                return Fail("Invalid match key: Invalid LPM value " + field +
                            ", use '/' to separate prefix and length");
            }
            if ((s = ParseKeyValue(parts[0], width, &key)) != Status::OK)
            {
                return s;
            }
            int64_t length = 0;
            if (ThriftInt(parts[1], 32, &length) != Status::OK)
            {
                return Unsupported("the prefix length of " + field + " ends the CLI");
            }
            m_command->key.emplace_back(Type::LPM, key, static_cast<int>(length));
            break;
        }
        case Program::MatchType::TERNARY: {
            std::vector<std::string> parts = SplitPy(field, "&&&");
            if (parts.size() != 2)
            {
                return Fail("Invalid match key: Invalid ternary value " + field +
                            ", use '&&&' to separate key and mask");
            }
            if ((s = ParseKeyValue(parts[0], width, &key)) == Status::OK &&
                (s = ParseKeyValue(parts[1], width, &mask)) == Status::OK)
            {
                m_command->key.emplace_back(Type::TERNARY, key, mask);
            }
            break;
        }
        case Program::MatchType::VALID: {
            PyInteger v;
            if (!ParsePyInt(field, 10, &v))
            {
                return Unsupported("the valid key " + field + " ends the CLI");
            }
            m_command->key.emplace_back(Type::VALID,
                                        std::string(1, v.magnitude.empty() ? '\0' : '\1'));
            break;
        }
        case Program::MatchType::RANGE: {
            std::vector<std::string> parts = SplitPy(field, "->");
            if (parts.size() != 2)
            {
                return Fail("Invalid match key: Invalid range value " + field +
                            ", use '->' to separate range start and range end");
            }
            if ((s = ParseKeyValue(parts[0], width, &key)) != Status::OK ||
                (s = ParseKeyValue(parts[1], width, &mask)) != Status::OK)
            {
                return s;
            }
            if (key > mask)
            {
                return Fail("Invalid match key: start is less than end in expression " + field);
            }
            m_command->key.emplace_back(Type::RANGE, key, mask);
            break;
        }
        }
        if (s != Status::OK)
        {
            return s;
        }
    }
    return Status::OK;
}

Status
LineParser::TableAdd()
{
    if (!AtLeast(3))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    const Program::Action* action = GetAction(*table, m_args[1]);
    if (!action)
    {
        return Error("Table " + m_args[0] + " has no action " + m_args[1]);
    }
    int64_t priority = 0;
    if (table->type == Program::MatchType::TERNARY || table->type == Program::MatchType::RANGE)
    {
        std::string last = m_args.back();
        m_args.pop_back();
        Status s = ThriftInt(last, 32, &priority);
        if (s == Status::ERROR)
        {
            return Error("Table is ternary, but could not extract a valid priority from args");
        }
        if (s == Status::UNSUPPORTED)
        {
            return Unsupported("the priority " + last + " does not fit the CLI's Thrift call");
        }
        if (m_args.size() == 2)
        {
            return Unsupported("it has no match key (the CLI ends)");
        }
    }
    // The match key ends at "=>"; without one, at the last argument
    size_t arrow = 2;
    while (arrow + 1 < m_args.size() && m_args[arrow] != "=>")
    {
        arrow++;
    }
    const size_t keyFields = arrow - 2;
    const size_t params = (m_args[arrow] == "=>") ? m_args.size() - arrow - 1 : 0;
    if (keyFields != table->key.size())
    {
        return Error("Table " + m_args[0] + " needs " + Str(table->key.size()) + " key fields");
    }
    if (params != action->widths.size())
    {
        return Error("Action " + action->name + " needs " + Str(action->widths.size()) +
                     " parameters");
    }
    Status s = ParseRuntimeData(*action, arrow + 1, params);
    if (s != Status::OK)
    {
        return s;
    }
    if ((s = ParseMatchKey(*table, 2)) != Status::OK)
    {
        return s;
    }
    m_command->op = Op::TABLE_ADD;
    m_command->name = table->name;
    m_command->action = action->name;
    m_command->numbers = {priority};
    return Status::OK;
}

Status
LineParser::TableSetDefault()
{
    if (!AtLeast(2))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    const Program::Action* action = GetAction(*table, m_args[1]);
    if (!action)
    {
        return Error("Table " + m_args[0] + " has no action " + m_args[1]);
    }
    if (m_args.size() - 2 != action->widths.size())
    {
        return Error("Action " + m_args[1] + " needs " + Str(action->widths.size()) +
                     " parameters");
    }
    Status s = ParseRuntimeData(*action, 2, m_args.size() - 2);
    if (s != Status::OK)
    {
        return s;
    }
    m_command->op = Op::TABLE_SET_DEFAULT;
    m_command->name = table->name;
    m_command->action = action->name;
    return Status::OK;
}

Status
LineParser::TableSetTimeout()
{
    if (!Exactly(3))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    if (!table->timeout)
    {
        return Error("Table " + m_args[0] + " does not support entry timeouts");
    }
    Status s = Int(m_args[1], 32, "Bad format for entry handle");
    if (s == Status::OK)
    {
        s = Int(m_args[2], 32, "Bad format for timeout");
    }
    if (s != Status::OK)
    {
        return s;
    }
    m_command->op = Op::TABLE_SET_TIMEOUT;
    m_command->name = table->name;
    return Status::OK;
}

Status
LineParser::TableModify()
{
    if (!AtLeast(3))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    const Program::Action* action = GetAction(*table, m_args[1]);
    if (!action)
    {
        return Error("Table " + m_args[0] + " has no action " + m_args[1]);
    }
    Status s = Int(m_args[2], 32, "Bad format for entry handle");
    if (s != Status::OK)
    {
        return s;
    }
    if (m_args.size() == 3)
    {
        // It reads args[3] to look for "=>"
        return Unsupported("it has no action data (the CLI ends)");
    }
    if ((s = ParseActionData(*action, m_args[3] == "=>" ? 4 : 3)) != Status::OK)
    {
        return s;
    }
    m_command->op = Op::TABLE_MODIFY;
    m_command->name = table->name;
    m_command->action = action->name;
    return Status::OK;
}

Status
LineParser::TableDelete()
{
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    Status s = Int(m_args[1], 32, "Bad format for entry handle");
    if (s == Status::OK)
    {
        m_command->op = Op::TABLE_DELETE;
        m_command->name = table->name;
    }
    return s;
}

Status
LineParser::TableClear()
{
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    m_command->op = Op::TABLE_CLEAR;
    m_command->name = table->name;
    return Status::OK;
}

Status
LineParser::TableResetDefault()
{
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    m_command->op = Op::TABLE_RESET_DEFAULT;
    m_command->name = table->name;
    return Status::OK;
}

Status
LineParser::ActProfCreateMember()
{
    if (!AtLeast(2))
    {
        return Status::ERROR;
    }
    const Program::ActionProfile* profile = GetProfile(m_args[0]);
    if (!profile)
    {
        return Status::ERROR;
    }
    const Program::Action* action = GetAction(*profile, m_args[1]);
    if (!action)
    {
        return Error("Action profile '" + m_args[0] + "' has no action '" + m_args[1] + "'");
    }
    Status s = ParseActionData(*action, 2);
    if (s == Status::OK)
    {
        m_command->op = Op::ACT_PROF_ADD_MEMBER;
        m_command->name = profile->name;
        m_command->action = action->name;
    }
    return s;
}

Status
LineParser::ActProfDeleteMember()
{
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    const Program::ActionProfile* profile = GetProfile(m_args[0]);
    if (!profile)
    {
        return Status::ERROR;
    }
    Status s = Int(m_args[1], 32, "Bad format for member handle");
    if (s == Status::OK)
    {
        m_command->op = Op::ACT_PROF_DELETE_MEMBER;
        m_command->name = profile->name;
    }
    return s;
}

Status
LineParser::ActProfModifyMember()
{
    if (!AtLeast(3))
    {
        return Status::ERROR;
    }
    const Program::ActionProfile* profile = GetProfile(m_args[0]);
    if (!profile)
    {
        return Status::ERROR;
    }
    const Program::Action* action = GetAction(*profile, m_args[1]);
    if (!action)
    {
        return Error("Action profile '" + m_args[0] + "' has no action '" + m_args[1] + "'");
    }
    Status s = Int(m_args[2], 32, "Bad format for member handle");
    if (s != Status::OK)
    {
        return s;
    }
    if (m_args.size() == 3)
    {
        // It reads args[3] to look for "=>"
        return Unsupported("it has no action data (the CLI ends)");
    }
    if ((s = ParseActionData(*action, m_args[3] == "=>" ? 4 : 3)) != Status::OK)
    {
        return s;
    }
    m_command->op = Op::ACT_PROF_MODIFY_MEMBER;
    m_command->name = profile->name;
    m_command->action = action->name;
    return Status::OK;
}

Status
LineParser::ActProfCreateGroup()
{
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    const Program::ActionProfile* profile = GetProfile(m_args[0]);
    if (!profile)
    {
        return Status::ERROR;
    }
    Status s = CheckSelector(*profile);
    if (s == Status::OK)
    {
        m_command->op = Op::ACT_PROF_CREATE_GROUP;
        m_command->name = profile->name;
    }
    return s;
}

Status
LineParser::ActProfDeleteGroup()
{
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    const Program::ActionProfile* profile = GetProfile(m_args[0]);
    if (!profile)
    {
        return Status::ERROR;
    }
    Status s = CheckSelector(*profile);
    if (s == Status::OK)
    {
        s = Int(m_args[1], 32, "Bad format for group handle");
    }
    if (s == Status::OK)
    {
        m_command->op = Op::ACT_PROF_DELETE_GROUP;
        m_command->name = profile->name;
    }
    return s;
}

/// act_prof_add_member_to_group and act_prof_remove_member_from_group
Status
LineParser::ActProfGroupMember(bool add)
{
    if (!Exactly(3))
    {
        return Status::ERROR;
    }
    const Program::ActionProfile* profile = GetProfile(m_args[0]);
    if (!profile)
    {
        return Status::ERROR;
    }
    Status s = CheckSelector(*profile);
    if (s == Status::OK)
    {
        s = Int(m_args[1], 32, "Bad format for member handle");
    }
    if (s == Status::OK)
    {
        s = Int(m_args[2], 32, "Bad format for group handle");
    }
    if (s == Status::OK)
    {
        m_command->op =
            add ? Op::ACT_PROF_ADD_MEMBER_TO_GROUP : Op::ACT_PROF_REMOVE_MEMBER_FROM_GROUP;
        m_command->name = profile->name;
    }
    return s;
}

/// indirect_add_common(): table_indirect_add, or table_indirect_add_with_group if \p ws
Status
LineParser::IndirectAdd(bool ws)
{
    if (!AtLeast(2))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    Status s = CheckIndirect(*table, ws);
    if (s != Status::OK)
    {
        return s;
    }
    int64_t priority = 0;
    if (table->type == Program::MatchType::TERNARY || table->type == Program::MatchType::RANGE)
    {
        std::string last = m_args.back();
        m_args.pop_back();
        s = ThriftInt(last, 32, &priority);
        if (s == Status::ERROR)
        {
            return Error("Table is ternary, but could not extract a valid priority from args");
        }
        if (s == Status::UNSUPPORTED)
        {
            return Unsupported("the priority " + last + " does not fit the CLI's Thrift call");
        }
        if (m_args.size() == 1)
        {
            return Unsupported("it has no match key (the CLI ends)");
        }
    }
    // The match key ends at "=>"; without one, at the last argument
    size_t arrow = 1;
    while (arrow + 1 < m_args.size() && m_args[arrow] != "=>")
    {
        arrow++;
    }
    if (m_args.size() != arrow + 2)
    {
        return Error("Invalid arguments, could not find handle");
    }
    if ((s = Int(m_args[arrow + 1], 32, "Bad format for handle")) != Status::OK)
    {
        return s;
    }
    if (arrow - 1 != table->key.size())
    {
        // The CLI does not count the key fields: with more it ends, with fewer
        // it sends a shorter key
        return Unsupported("it has " + Str(arrow - 1) + " key fields, the table " +
                           Str(table->key.size()));
    }
    if ((s = ParseMatchKey(*table, 1)) != Status::OK)
    {
        return s;
    }
    m_command->op = ws ? Op::INDIRECT_WS_ADD : Op::INDIRECT_ADD;
    m_command->name = table->name;
    m_command->numbers.push_back(priority);
    return Status::OK;
}

Status
LineParser::IndirectDelete()
{
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    Status s = CheckIndirect(*table, false);
    if (s == Status::OK)
    {
        s = Int(m_args[1], 32, "Bad format for entry handle");
    }
    if (s == Status::OK)
    {
        m_command->op = Op::INDIRECT_DELETE;
        m_command->name = table->name;
    }
    return s;
}

/// indirect_set_default_common(): table_indirect_set_default, or
/// table_indirect_set_default_with_group if \p ws
Status
LineParser::IndirectSetDefault(bool ws)
{
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    Status s = CheckIndirect(*table, ws);
    if (s == Status::OK)
    {
        s = Int(m_args[1], 32, "Bad format for handle");
    }
    if (s == Status::OK)
    {
        m_command->op = ws ? Op::INDIRECT_WS_SET_DEFAULT_GROUP : Op::INDIRECT_SET_DEFAULT_MEMBER;
        m_command->name = table->name;
    }
    return s;
}

Status
LineParser::IndirectResetDefault()
{
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    // The CLI does not check that the table is indirect
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    m_command->op = Op::INDIRECT_RESET_DEFAULT;
    m_command->name = table->name;
    return Status::OK;
}

/// ports_to_port_map_str() of m_args[first, end)
Status
LineParser::ParsePortMap(size_t first, size_t end, const std::string& description, std::string* map)
{
    std::vector<int64_t> ports;
    for (size_t i = first; i < end; i++)
    {
        PyInteger v;
        if (!ParsePyInt(m_args[i], 10, &v) || v.negative)
        {
            return Error("'" + m_args[i] + "' is not a valid " + description + " number");
        }
        int64_t port = 0;
        if (!FitsThrift(v, 32, &port))
        {
            return Unsupported("the " + description + " number " + m_args[i] + " is too large");
        }
        ports.push_back(port);
    }
    std::sort(ports.begin(), ports.end());
    int64_t last = 0;
    map->clear();
    for (int64_t port : ports)
    {
        if (port == last - 1)
        {
            return Error("Found duplicate " + description + " number '" + std::to_string(port) +
                         "'");
        }
        if (port >= 65536)
        {
            return Unsupported("the " + description + " number " + std::to_string(port) +
                               " is too large");
        }
        map->append(static_cast<size_t>(port - last), '0');
        map->push_back('1');
        last = port + 1;
    }
    std::reverse(map->begin(), map->end());
    return Status::OK;
}

Status
LineParser::McMgrpCreate()
{
    if (!m_target.pre)
    {
        return Unsupported("this switch has no packet replication engine for the CLI");
    }
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    Status s = Int(m_args[0], 32, "Bad format for multicast group id");
    if (s == Status::OK)
    {
        m_command->op = Op::MC_MGRP_CREATE;
    }
    return s;
}

Status
LineParser::McNodeCreate()
{
    if (!m_target.pre)
    {
        return Unsupported("this switch has no packet replication engine for the CLI");
    }
    if (!AtLeast(1))
    {
        return Status::ERROR;
    }
    PyInteger rid;
    if (!ParsePyInt(m_args[0], 10, &rid))
    {
        return Error("Bad format for rid");
    }
    Status s = ParsePortsAndLags();
    if (s != Status::OK)
    {
        return s;
    }
    int64_t value = 0;
    if (!FitsThrift(rid, 32, &value))
    {
        return Unsupported("the rid " + m_args[0] + " does not fit the CLI's Thrift call");
    }
    m_command->op = Op::MC_NODE_CREATE;
    m_command->numbers = {value};
    return Status::OK;
}

/// parse_ports_and_lags() of the PRE with LAGs: the ports from m_args[1] up to
/// "|", then the LAGs
Status
LineParser::ParsePortsAndLags()
{
    size_t bar = 1;
    while (bar < m_args.size() && m_args[bar] != "|")
    {
        bar++;
    }
    Status s = ParsePortMap(1, bar, "port", &m_command->ports);
    if (s == Status::OK)
    {
        s = ParsePortMap(std::min(bar + 1, m_args.size()), m_args.size(), "lag", &m_command->lags);
    }
    return s;
}

Status
LineParser::McMgrpDestroy()
{
    if (!m_target.pre)
    {
        return Unsupported("this switch has no packet replication engine for the CLI");
    }
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    Status s = Int(m_args[0], 32, "Bad format for multicast group id");
    if (s == Status::OK)
    {
        m_command->op = Op::MC_MGRP_DESTROY;
    }
    return s;
}

Status
LineParser::McNodeUpdate()
{
    if (!m_target.pre)
    {
        return Unsupported("this switch has no packet replication engine for the CLI");
    }
    if (!AtLeast(2))
    {
        return Status::ERROR;
    }
    PyInteger node;
    if (!ParsePyInt(m_args[0], 10, &node))
    {
        return Error("Bad format for node handle");
    }
    Status s = ParsePortsAndLags();
    if (s != Status::OK)
    {
        return s;
    }
    int64_t value = 0;
    if (!FitsThrift(node, 32, &value))
    {
        return Unsupported("the node handle " + m_args[0] + " does not fit the CLI's Thrift call");
    }
    m_command->op = Op::MC_NODE_UPDATE;
    m_command->numbers = {value};
    return Status::OK;
}

Status
LineParser::McNodeDissociate()
{
    if (!m_target.pre)
    {
        return Unsupported("this switch has no packet replication engine for the CLI");
    }
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    Status s = Int(m_args[0], 32, "Bad format for multicast group id");
    if (s == Status::OK)
    {
        s = Int(m_args[1], 32, "Bad format for node handle");
    }
    if (s == Status::OK)
    {
        m_command->op = Op::MC_NODE_DISSOCIATE;
    }
    return s;
}

Status
LineParser::McNodeDestroy()
{
    if (!m_target.pre)
    {
        return Unsupported("this switch has no packet replication engine for the CLI");
    }
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    // The CLI reads the handle without catching a bad format
    int64_t value = 0;
    if (ThriftInt(m_args[0], 32, &value) != Status::OK)
    {
        return Unsupported("the node handle " + m_args[0] + " ends the CLI");
    }
    m_command->op = Op::MC_NODE_DESTROY;
    m_command->numbers = {value};
    return Status::OK;
}

Status
LineParser::McNodeAssociate()
{
    if (!m_target.pre)
    {
        return Unsupported("this switch has no packet replication engine for the CLI");
    }
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    Status s = Int(m_args[0], 32, "Bad format for multicast group id");
    if (s == Status::OK)
    {
        s = Int(m_args[1], 32, "Bad format for node handle");
    }
    if (s == Status::OK)
    {
        m_command->op = Op::MC_NODE_ASSOCIATE;
    }
    return s;
}

Status
LineParser::McSetLagMembership()
{
    if (!m_target.pre)
    {
        return Unsupported("this switch has no packet replication engine for the CLI");
    }
    if (!AtLeast(2))
    {
        return Status::ERROR;
    }
    PyInteger lag;
    if (!ParsePyInt(m_args[0], 10, &lag))
    {
        return Error("Bad format for lag index");
    }
    Status s = ParsePortMap(1, m_args.size(), "lag", &m_command->ports);
    if (s != Status::OK)
    {
        return s;
    }
    int64_t value = 0;
    if (!FitsThrift(lag, 16, &value))
    {
        return Unsupported("the lag index " + m_args[0] + " does not fit the CLI's Thrift call");
    }
    m_command->op = Op::MC_SET_LAG_MEMBERSHIP;
    m_command->numbers = {value};
    return Status::OK;
}

Status
LineParser::MirroringAdd(bool multicast)
{
    if (!m_target.service)
    {
        return Unsupported("this switch has no Thrift service for it");
    }
    if (m_target.cli == P4FlowTableLoader::Cli::PSA_SWITCH)
    {
        // psa_switch_CLI ends at any error of its own commands (its error
        // handler names an exception that it does not import), and its
        // mirroring_add reads two arguments without checking their number
        if (m_args.size() != 2)
        {
            return Unsupported("psa_switch_CLI stops at it");
        }
    }
    else if (!Exactly(2))
    {
        return Status::ERROR;
    }
    Status s = ParseInt(m_args[0], "mirror_id", 32);
    if (s == Status::OK)
    {
        s = ParseInt(m_args[1], multicast ? "mgrp" : "egress_port", 32);
    }
    if (s == Status::ERROR && m_target.cli == P4FlowTableLoader::Cli::PSA_SWITCH)
    {
        return Unsupported("psa_switch_CLI stops at it");
    }
    if (s == Status::OK)
    {
        m_command->op = multicast ? Op::MIRRORING_ADD_MC : Op::MIRRORING_ADD;
    }
    return s;
}

Status
LineParser::MirroringDelete()
{
    // psa_switch_CLI calls an RPC that the "psa_switch" service does not have
    if (!m_target.service || m_target.cli != P4FlowTableLoader::Cli::SIMPLE_SWITCH)
    {
        return Unsupported("only simple_switch_CLI runs it on this switch");
    }
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    Status s = ParseInt(m_args[0], "mirror_id", 32);
    if (s == Status::OK)
    {
        m_command->op = Op::MIRRORING_DELETE;
    }
    return s;
}

Status
LineParser::SetQueue(bool rate)
{
    if (!m_target.service)
    {
        return Unsupported("this switch has no Thrift service for it");
    }
    if (!m_target.queues)
    {
        // The CLI's call changes nothing on this switch
        return Unsupported("this switch has no egress queues");
    }
    const bool psa = (m_target.cli == P4FlowTableLoader::Cli::PSA_SWITCH);
    if (m_args.empty())
    {
        if (psa)
        {
            return Unsupported("psa_switch_CLI stops at it");
        }
        return Error("Insufficient number of args");
    }
    // simple_switch_CLI: <value> [<port> [<priority>]]; psa_switch_CLI: <value> [<port>]
    const size_t used = std::min(m_args.size(), psa ? size_t{2} : size_t{3});
    Status s = ParseInt(m_args[0], rate ? "rate_pps" : "nb_pkts", rate ? 64 : 32);
    if (s == Status::OK && used >= 2)
    {
        s = ParseInt(m_args[1], "egress_port", 32);
    }
    if (s == Status::OK && used == 3)
    {
        s = ParseInt(m_args[2], "priority", 32);
    }
    if (s == Status::ERROR && psa)
    {
        return Unsupported("psa_switch_CLI stops at it");
    }
    if (s != Status::OK)
    {
        return s;
    }
    if (used == 3 && (m_command->numbers[2] < 0 ||
                      static_cast<uint64_t>(m_command->numbers[2]) >= m_target.priorities))
    {
        // The queues throw std::out_of_range, which ends the CLI
        return Unsupported("priority " + m_args[2] + " is not a queue of the switch");
    }
    m_command->op = rate ? Op::QUEUE_RATE : Op::QUEUE_DEPTH;
    return Status::OK;
}

/// set_node_rate and set_node_limit: the entries of NodeRates or NodeLimits,
/// separated by spaces or commas; the scheduler checks them when they run
Status
LineParser::NodeSettings(Op op)
{
    if (!AtLeast(1))
    {
        return Status::ERROR;
    }
    std::string text;
    for (const std::string& arg : m_args)
    {
        const size_t first = arg.find_first_not_of(',');
        if (first != std::string::npos)
        {
            text += (text.empty() ? "" : ",") +
                    arg.substr(first, arg.find_last_not_of(',') - first + 1);
        }
    }
    if (text.empty())
    {
        return Error("Insufficient number of args");
    }
    m_command->name = text;
    m_command->op = op;
    return Status::OK;
}

/// The rates <rate>:<burst> of m_args from \p first
Status
LineParser::ParseRates(size_t first)
{
    bool tooLarge = false;
    for (size_t i = first; i < m_args.size(); i++)
    {
        std::vector<std::string> parts = SplitPy(m_args[i], ":");
        double rate = 0;
        PyInteger burst;
        if (parts.size() != 2 || !ParsePyFloat(parts[0], &rate) ||
            !ParsePyInt(parts[1], 10, &burst))
        {
            return Error("Error while parsing rates");
        }
        int64_t value = 0;
        tooLarge = tooLarge || !FitsThrift(burst, 32, &value);
        // The handler casts the i32 to size_t
        m_command->rates.push_back(
            bm::Meter::rate_config_t::make(rate, static_cast<size_t>(static_cast<int32_t>(value))));
    }
    if (tooLarge)
    {
        return Unsupported("a burst size does not fit the CLI's Thrift call");
    }
    return Status::OK;
}

Status
LineParser::MeterArraySetRates()
{
    if (!AtLeast(1))
    {
        return Status::ERROR;
    }
    std::string full = Program::Lookup(m_program.meterSuffixes, m_args[0]);
    if (full.empty())
    {
        return Error("Invalid meter name (" + m_args[0] + ")");
    }
    const Program::Meter& meter = m_program.meters.at(full);
    if (meter.rateCount < 0)
    {
        return Unsupported("the meter has no rate_count (the CLI ends)");
    }
    if (m_args.size() - 1 != static_cast<size_t>(meter.rateCount))
    {
        return Error("Invalid number of rates, expected " + std::to_string(meter.rateCount) +
                     " but got " + Str(m_args.size() - 1));
    }
    Status s = ParseRates(1);
    if (s == Status::OK)
    {
        m_command->op = Op::METER_ARRAY_SET_RATES;
        m_command->name = meter.name;
    }
    return s;
}

Status
LineParser::MeterSetRates()
{
    if (!AtLeast(2))
    {
        return Status::ERROR;
    }
    std::string full = Program::Lookup(m_program.meterSuffixes, m_args[0]);
    if (full.empty())
    {
        return Error("Invalid meter name (" + m_args[0] + ")");
    }
    const Program::Meter& meter = m_program.meters.at(full);
    PyInteger index;
    if (!ParsePyInt(m_args[1], 10, &index))
    {
        return Error("Bad format for index");
    }
    if (meter.rateCount < 0)
    {
        return Unsupported("the meter has no rate_count (the CLI ends)");
    }
    if (m_args.size() - 2 != static_cast<size_t>(meter.rateCount))
    {
        return Error("Invalid number of rates, expected " + std::to_string(meter.rateCount) +
                     " but got " + Str(m_args.size() - 2));
    }
    Status s = ParseRates(2);
    if (s != Status::OK)
    {
        return s;
    }
    if (meter.direct && !meter.binding)
    {
        return Unsupported("the direct meter has no table");
    }
    int64_t value = 0;
    if (!FitsThrift(index, 32, &value))
    {
        return Unsupported("the index " + m_args[1] + " does not fit the CLI's Thrift call");
    }
    m_command->op = meter.direct ? Op::TABLE_METER_SET_RATES : Op::METER_SET_RATES;
    m_command->name = meter.direct ? meter.table : meter.name;
    m_command->numbers = {value};
    return Status::OK;
}

Status
LineParser::RegisterWrite()
{
    if (!Exactly(3))
    {
        return Status::ERROR;
    }
    std::string full = Program::Lookup(m_program.registerSuffixes, m_args[0]);
    if (full.empty())
    {
        return Error("Invalid register name (" + m_args[0] + ")");
    }
    PyInteger index;
    PyInteger value;
    if (!ParsePyInt(m_args[1], 10, &index))
    {
        return Error("Bad format for index");
    }
    if (!ParsePyInt(m_args[2], 10, &value))
    {
        return Error("Bad format for value, must be an integer");
    }
    int64_t i = 0;
    int64_t v = 0;
    if (!FitsThrift(index, 32, &i) || !FitsThrift(value, 64, &v))
    {
        return Unsupported("a number does not fit the CLI's Thrift call");
    }
    m_command->op = Op::REGISTER_WRITE;
    m_command->name = full;
    m_command->numbers = {i, v};
    return Status::OK;
}

Status
LineParser::RegisterReset()
{
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    std::string full = Program::Lookup(m_program.registerSuffixes, m_args[0]);
    if (full.empty())
    {
        return Error("Invalid register name (" + m_args[0] + ")");
    }
    m_command->op = Op::REGISTER_RESET;
    m_command->name = full;
    return Status::OK;
}

Status
LineParser::CounterReset()
{
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    std::string full = Program::Lookup(m_program.counterSuffixes, m_args[0]);
    if (full.empty())
    {
        return Error("Invalid counter name (" + m_args[0] + ")");
    }
    const Program::Counter& counter = m_program.counters.at(full);
    // Unlike counter_write, it gives a counter array by its full name
    m_command->op = counter.direct ? Op::TABLE_COUNTER_RESET : Op::COUNTER_RESET;
    m_command->name = counter.direct ? counter.table : counter.name;
    return Status::OK;
}

Status
LineParser::CounterWrite()
{
    if (!Exactly(4))
    {
        return Status::ERROR;
    }
    std::string full = Program::Lookup(m_program.counterSuffixes, m_args[0]);
    if (full.empty())
    {
        return Error("Invalid counter name (" + m_args[0] + ")");
    }
    const Program::Counter& counter = m_program.counters.at(full);
    PyInteger numbers[3];
    const char* what[3] = {"index", "packets", "bytes"};
    for (size_t i = 0; i < 3; i++)
    {
        if (!ParsePyInt(m_args[i + 1], 10, &numbers[i]))
        {
            return Error(std::string("Bad format for ") + what[i]);
        }
    }
    int64_t values[3] = {0, 0, 0};
    if (!FitsThrift(numbers[0], 32, &values[0]) || !FitsThrift(numbers[1], 64, &values[1]) ||
        !FitsThrift(numbers[2], 64, &values[2]))
    {
        return Unsupported("a number does not fit the CLI's Thrift call");
    }
    m_command->op = counter.direct ? Op::TABLE_COUNTER_WRITE : Op::COUNTER_WRITE;
    // A counter array goes by the name as the line gives it, a direct counter by its table
    m_command->name = counter.direct ? counter.table : m_args[0];
    m_command->numbers = {values[0], values[1], values[2]};
    return Status::OK;
}

Status
LineParser::ResetState()
{
    if (!Exactly(0))
    {
        return Status::ERROR;
    }
    m_command->op = Op::RESET_STATE;
    return Status::OK;
}

/// pvs_add, pvs_remove (with parse_pvs_value()), pvs_get, pvs_clear
Status
LineParser::ParseVset(Op op)
{
    const bool hasValue = (op == Op::PVS_ADD || op == Op::PVS_REMOVE);
    if (!Exactly(hasValue ? 2 : 1))
    {
        return Status::ERROR;
    }
    std::string full = Program::Lookup(m_program.parseVsetSuffixes, m_args[0]);
    if (full.empty())
    {
        return Error("Invalid parser value set name (" + m_args[0] + ")");
    }
    // The CLI sends the name as the line gives it, not the full name
    m_command->op = op;
    m_command->name = m_args[0];
    if (!hasValue)
    {
        return Status::OK;
    }
    PyInteger v;
    if (!ParsePyInt(m_args[1], 0, &v))
    {
        return Error("Invalid input, could not cast to integer, try in hex with 0x prefix");
    }
    const int width = m_program.parseVsets.at(full);
    if (width < 0)
    {
        return Unsupported("the parser value set has no integer width (the CLI ends)");
    }
    // input_ > (1 << bitwidth) - 1: more bits than the width
    size_t bits = 0;
    if (!v.negative && !v.magnitude.empty())
    {
        bits = (v.magnitude.size() - 1) * 8;
        for (unsigned top = v.magnitude.back(); top != 0; top >>= 1)
        {
            bits++;
        }
    }
    if (bits > static_cast<size_t>(width))
    {
        return Error("Input is too large, it should fit within " + std::to_string(width) + " bits");
    }
    // int_to_bytes(input_, (bitwidth + 7) / 8): the value in (bitwidth + 7) / 8
    // bytes, zeros if it is below zero. Python 3 divides as floats there, so
    // BMv2 1.15.9's CLI sends a byte more unless the width is 8n+1, and BMv2
    // stops on an assertion (ParseVSetCommon::add()); the loader sends the
    // bytes that BMv2 expects.
    const size_t n = v.negative ? 0 : v.magnitude.size();
    std::string bytes(static_cast<size_t>((width + 7) / 8) - n, '\0');
    for (size_t i = n; i-- > 0;)
    {
        bytes.push_back(static_cast<char>(v.magnitude[i]));
    }
    m_command->data = {bytes};
    return Status::OK;
}

/// set_crc16_parameters, set_crc32_parameters (set_crc_parameters_common())
Status
LineParser::SetCrcParameters(int width)
{
    if (!Exactly(6))
    {
        return Status::ERROR;
    }
    // The name exactly, no suffix
    auto it = m_program.crcCalcs.find(m_args[0]);
    if (it == m_program.crcCalcs.end() || it->second != width)
    {
        return Error("Invalid crc" + std::to_string(width) + "_custom name (" + m_args[0] + ")");
    }
    // hex_to_i16() and hex_to_i32(): int(h, 0), at most 0xffff (0xffffffff),
    // the upper half as negative numbers; a number below the Thrift type's
    // range ends the CLI only at the call
    const int64_t max = (int64_t{1} << width) - 1;
    bool fits = true;
    for (size_t i = 1; i <= 3; i++)
    {
        PyInteger v;
        if (!ParsePyInt(m_args[i], 0, &v))
        {
            return Unsupported("the value " + m_args[i] + " ends the CLI");
        }
        int64_t x = 0;
        const bool inInt64 = FitsThrift(v, 64, &x);
        if ((inInt64 && x > max) || (!inInt64 && !v.negative))
        {
            return Error("Integer cannot fit within " + std::to_string(width) + " bits");
        }
        if (!inInt64 || x < -(max / 2) - 1)
        {
            fits = false;
            x = 0;
        }
        else if (x > max / 2)
        {
            x -= max + 1;
        }
        m_command->numbers.push_back(x);
    }
    for (size_t i = 4; i <= 5; i++)
    {
        // parse_bool()
        const std::string& text = m_args[i];
        PyInteger v;
        bool value = false;
        if (text == "true" || text == "True")
        {
            value = true;
        }
        else if (text == "false" || text == "False")
        {
            value = false;
        }
        else if (ParsePyInt(text, 0, &v))
        {
            value = !v.magnitude.empty();
        }
        else
        {
            return Error("Invalid bool parameter");
        }
        m_command->numbers.push_back(value ? 1 : 0);
    }
    if (!fits)
    {
        return Unsupported("a value does not fit the CLI's Thrift call");
    }
    m_command->op = (width == 16) ? Op::CRC16_PARAMETERS : Op::CRC32_PARAMETERS;
    m_command->name = m_args[0];
    return Status::OK;
}

/// deprecated_act_prof(): \p substitute on the action profile of an indirect
/// table, which the line names. \p selector: the table must have a selector;
/// \p strict: not for an action profile of more tables.
Status
LineParser::Deprecated(Status (LineParser::*substitute)(), bool selector, bool strict)
{
    if (!AtLeast(1))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    Status s = CheckIndirect(*table, selector);
    if (s != Status::OK)
    {
        return s;
    }
    if (strict && m_program.profileRefs.at(table->profileSerial) > 1)
    {
        return Error("Legacy command does not work with shared action profiles");
    }
    // The substitute looks the action profile up by its name
    m_args[0] = table->profile;
    return (this->*substitute)();
}

/// show_tables, show_actions, show_pvs, show_ports, switch_info
Status
LineParser::NoArguments()
{
    return Exactly(0) ? Prints() : Status::ERROR;
}

/// table_info, table_show_actions
Status
LineParser::TableInfo()
{
    if (!Exactly(1) || !GetTable(m_args[0]))
    {
        return Status::ERROR;
    }
    return Prints();
}

Status
LineParser::TableNumEntries()
{
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    m_command->op = Op::TABLE_NUM_ENTRIES;
    m_command->name = table->name;
    return Status::OK;
}

/// table_dump: of its calls, only the one for the default entry can fail
Status
LineParser::TableDump()
{
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    m_command->op = Op::TABLE_DUMP;
    m_command->name = table->name;
    return Status::OK;
}

Status
LineParser::TableDumpEntry()
{
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    const Program::Table* table = GetTable(m_args[0]);
    if (!table)
    {
        return Status::ERROR;
    }
    Status s = Int(m_args[1], 32, "Bad format for entry handle");
    if (s == Status::OK)
    {
        m_command->op = Op::TABLE_GET_ENTRY;
        m_command->name = table->name;
    }
    return s;
}

Status
LineParser::TableDumpEntryFromKey()
{
    if (!AtLeast(1))
    {
        return Status::ERROR;
    }
    const std::string tableName = m_args[0];
    const Program::Table* table = GetTable(tableName);
    if (!table)
    {
        return Status::ERROR;
    }
    int64_t priority = 0;
    if (table->type == Program::MatchType::TERNARY || table->type == Program::MatchType::RANGE)
    {
        // The last argument, even if it is the table's name
        std::string last = m_args.back();
        m_args.pop_back();
        Status s = ThriftInt(last, 32, &priority);
        if (s == Status::ERROR)
        {
            return Error("Table is ternary, but could not extract a valid priority from args");
        }
        if (s == Status::UNSUPPORTED)
        {
            return Unsupported("the priority " + last + " does not fit the CLI's Thrift call");
        }
    }
    const size_t keyFields = m_args.empty() ? 0 : m_args.size() - 1;
    if (keyFields != table->key.size())
    {
        return Error("Table " + tableName + " needs " + Str(table->key.size()) + " key fields");
    }
    if (table->key.empty())
    {
        // BMv2 returns the default entry, which the CLI cannot print
        return Unsupported("the CLI ends at the entry of a keyless table");
    }
    Status s = ParseMatchKey(*table, 1);
    if (s == Status::OK)
    {
        m_command->op = Op::TABLE_GET_ENTRY_FROM_KEY;
        m_command->name = table->name;
        m_command->numbers = {priority};
    }
    return s;
}

/// act_prof_dump: its calls cannot fail
Status
LineParser::ActProfDump()
{
    if (!Exactly(1) || !GetProfile(m_args[0]))
    {
        return Status::ERROR;
    }
    return Prints();
}

Status
LineParser::ActProfDumpMember()
{
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    const Program::ActionProfile* profile = GetProfile(m_args[0]);
    if (!profile)
    {
        return Status::ERROR;
    }
    Status s = Int(m_args[1], 32, "Bad format for member handle");
    if (s == Status::OK)
    {
        m_command->op = Op::ACT_PROF_GET_MEMBER;
        m_command->name = profile->name;
    }
    return s;
}

Status
LineParser::ActProfDumpGroup()
{
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    const Program::ActionProfile* profile = GetProfile(m_args[0]);
    if (!profile)
    {
        return Status::ERROR;
    }
    Status s = Int(m_args[1], 32, "Bad format for group handle");
    if (s == Status::OK)
    {
        m_command->op = Op::ACT_PROF_GET_GROUP;
        m_command->name = profile->name;
    }
    return s;
}

Status
LineParser::CounterRead()
{
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    std::string full = Program::Lookup(m_program.counterSuffixes, m_args[0]);
    if (full.empty())
    {
        return Error("Invalid counter name (" + m_args[0] + ")");
    }
    const Program::Counter& counter = m_program.counters.at(full);
    PyInteger index;
    if (!ParsePyInt(m_args[1], 10, &index))
    {
        return Error("Bad format for index");
    }
    int64_t value = 0;
    if (!FitsThrift(index, 32, &value))
    {
        return Unsupported("the index " + m_args[1] + " does not fit the CLI's Thrift call");
    }
    // A direct counter goes by its table and the entry handle
    m_command->op = counter.direct ? Op::TABLE_COUNTER_READ : Op::COUNTER_READ;
    m_command->name = counter.direct ? counter.table : counter.name;
    m_command->numbers = {value};
    return Status::OK;
}

/// register_read <name> [<index>]: without an index, the whole array
Status
LineParser::RegisterRead()
{
    if (!AtLeast(1))
    {
        return Status::ERROR;
    }
    std::string full = Program::Lookup(m_program.registerSuffixes, m_args[0]);
    if (full.empty())
    {
        return Error("Invalid register name (" + m_args[0] + ")");
    }
    m_command->name = full;
    if (m_args.size() == 1)
    {
        m_command->op = Op::REGISTER_READ_ALL;
        return Status::OK;
    }
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    PyInteger index;
    if (!ParsePyInt(m_args[1], 10, &index))
    {
        return Error("Bad format for index");
    }
    int64_t value = 0;
    if (!FitsThrift(index, 32, &value))
    {
        return Unsupported("the index " + m_args[1] + " does not fit the CLI's Thrift call");
    }
    m_command->op = Op::REGISTER_READ;
    m_command->numbers = {value};
    return Status::OK;
}

Status
LineParser::MeterGetRates()
{
    if (!Exactly(2))
    {
        return Status::ERROR;
    }
    std::string full = Program::Lookup(m_program.meterSuffixes, m_args[0]);
    if (full.empty())
    {
        return Error("Invalid meter name (" + m_args[0] + ")");
    }
    const Program::Meter& meter = m_program.meters.at(full);
    PyInteger index;
    if (!ParsePyInt(m_args[1], 10, &index))
    {
        return Error("Bad format for index");
    }
    if (meter.direct && !meter.binding)
    {
        return Unsupported("the direct meter has no table");
    }
    int64_t value = 0;
    if (!FitsThrift(index, 32, &value))
    {
        return Unsupported("the index " + m_args[1] + " does not fit the CLI's Thrift call");
    }
    m_command->op = meter.direct ? Op::TABLE_METER_GET_RATES : Op::METER_GET_RATES;
    m_command->name = meter.direct ? meter.table : meter.name;
    m_command->numbers = {value};
    return Status::OK;
}

Status
LineParser::MirroringGet()
{
    // psa_switch_CLI stops at a session that does not exist, as at any failed
    // mirroring command, and the loader cannot know the sessions in advance
    if (!m_target.service || m_target.cli != P4FlowTableLoader::Cli::SIMPLE_SWITCH)
    {
        return Unsupported("only simple_switch_CLI runs it on this switch");
    }
    if (!Exactly(1))
    {
        return Status::ERROR;
    }
    Status s = ParseInt(m_args[0], "mirror_id", 32);
    if (s == Status::OK)
    {
        m_command->op = Op::MIRRORING_GET;
    }
    return s;
}

/// get_time_elapsed, get_time_since_epoch: they take no arguments and ignore any
Status
LineParser::SwitchTime()
{
    if (!m_target.service)
    {
        return Unsupported("this switch has no Thrift service for it");
    }
    return Prints();
}

} // namespace

// ---------------------------------------------------------------------------
// P4FlowTableLoader
// ---------------------------------------------------------------------------

P4FlowTableLoader::P4FlowTableLoader(const std::string& programJson, const Target& target)
    : m_target(target),
      m_program(std::make_unique<Program>())
{
    try
    {
        m_program->Read(programJson, target.cli);
    }
    catch (const std::exception&)
    {
        // jsoncpp throws on a value of an unexpected type
        m_program->usable = false;
    }
}

P4FlowTableLoader::~P4FlowTableLoader() = default;

P4FlowTableLoader::Target
P4FlowTableLoader::TargetOf(P4SwitchCore& core)
{
    Target target;
    const bool lagPre = core.get_cxt_component<bm::McSimplePreLAG>(0) != nullptr;
    if (auto* v1model = dynamic_cast<P4CoreV1model*>(&core))
    {
        target.cli = Cli::SIMPLE_SWITCH;
        target.pre = lagPre;
        target.service = true;
        target.queues = true;
        target.priorities = v1model->GetNQueuesPerPort();
    }
    else if (auto* psa = dynamic_cast<P4CorePsa*>(&core))
    {
        target.cli = Cli::PSA_SWITCH;
        target.pre = lagPre;
        target.service = true;
        target.queues = true;
        target.priorities = psa->GetNQueuesPerPort();
    }
    else if (dynamic_cast<P4PnaNic*>(&core))
    {
        // bm_CLI uses the "simple_pre" service, which the loader does not run
        target.cli = Cli::BM;
    }
    else
    {
        // The pipeline core: simple_switch_CLI; the "simple_switch" service
        // without egress queues
        target.cli = Cli::SIMPLE_SWITCH;
        target.pre = lagPre;
        target.service = true;
    }
    return target;
}

std::string
P4FlowTableLoader::CliName(Cli cli)
{
    switch (cli)
    {
    case Cli::SIMPLE_SWITCH:
        return "simple_switch_CLI";
    case Cli::PSA_SWITCH:
        return "psa_switch_CLI";
    case Cli::BM:
        return "bm_CLI";
    }
    return "";
}

std::string
P4FlowTableLoader::Parse(const std::vector<Line>& lines, std::string* command)
{
    m_commands.clear();
    if (lines.empty())
    {
        return "";
    }
    if (!m_program->usable)
    {
        if (command)
        {
            *command = "the P4 program";
        }
        return "the runtime CLI does not read this P4 program as P4sim expects";
    }
    m_commands.reserve(lines.size());
    for (const Line& line : lines)
    {
        Command parsed;
        parsed.line = line;
        std::string name;
        std::string why;
        if (LineParser(*m_program, m_target, &parsed).Parse(line.second, &name, &why) ==
            Status::UNSUPPORTED)
        {
            m_commands.clear();
            if (command)
            {
                *command = name;
            }
            return "line " + std::to_string(line.first) + ": " + name + ": " + why;
        }
        m_commands.push_back(std::move(parsed));
    }
    return "";
}

bool
P4FlowTableLoader::Apply(P4SwitchCore& core, const Report& report) const
{
    // The calls of the Thrift handlers, on the switch as they see it
    bm::SwitchWContexts& sw = core;
    std::shared_ptr<bm::McSimplePreLAG> pre = core.get_cxt_component<bm::McSimplePreLAG>(0);
    auto* v1model = dynamic_cast<P4CoreV1model*>(&core);
    auto* psa = dynamic_cast<P4CorePsa*>(&core);
    bool failed = false;
    auto fail = [&](const Command& c, const std::string& error) {
        failed = true;
        report(c.line, error);
    };
    // Thrift carries these numbers as i32; the handlers convert them
    auto i32 = [](int64_t n) { return static_cast<int32_t>(n); };
    auto size = [&](int64_t n) { return static_cast<size_t>(i32(n)); };
    auto entry = [&](int64_t n) { return static_cast<bm::entry_handle_t>(i32(n)); };
    auto member = [&](int64_t n) { return static_cast<bm::RuntimeInterface::mbr_hdl_t>(i32(n)); };
    auto group = [&](int64_t n) { return static_cast<bm::RuntimeInterface::grp_hdl_t>(i32(n)); };
    auto actionData = [](const Command& c) {
        bm::ActionData data;
        for (const std::string& d : c.data)
        {
            data.push_back_action_data(d.data(), static_cast<int>(d.size()));
        }
        return data;
    };
    auto table = [&](const Command& c, bm::MatchErrorCode rc) {
        if (rc != bm::MatchErrorCode::SUCCESS)
        {
            fail(c, TableError(rc));
        }
    };
    auto multicast = [&](const Command& c, bm::McSimplePre::McReturnCode rc) {
        if (rc != bm::McSimplePre::SUCCESS)
        {
            fail(c, PreError(rc));
        }
    };

    for (const Command& c : m_commands)
    {
        switch (c.op)
        {
        case Op::ERROR:
            fail(c, c.error);
            break;
        case Op::TABLE_MODIFY:
            table(c, sw.mt_modify_entry(0, c.name, entry(c.numbers[0]), c.action, actionData(c)));
            break;
        case Op::TABLE_DELETE:
            table(c, sw.mt_delete_entry(0, c.name, entry(c.numbers[0])));
            break;
        case Op::TABLE_CLEAR:
            table(c, sw.mt_clear_entries(0, c.name, false));
            break;
        case Op::TABLE_RESET_DEFAULT:
            table(c, sw.mt_reset_default_entry(0, c.name));
            break;
        case Op::ACT_PROF_ADD_MEMBER: {
            bm::RuntimeInterface::mbr_hdl_t handle = 0;
            table(c, sw.mt_act_prof_add_member(0, c.name, c.action, actionData(c), &handle));
            break;
        }
        case Op::ACT_PROF_DELETE_MEMBER:
            table(c, sw.mt_act_prof_delete_member(0, c.name, member(c.numbers[0])));
            break;
        case Op::ACT_PROF_MODIFY_MEMBER:
            table(c,
                  sw.mt_act_prof_modify_member(0,
                                               c.name,
                                               member(c.numbers[0]),
                                               c.action,
                                               actionData(c)));
            break;
        case Op::ACT_PROF_CREATE_GROUP: {
            bm::RuntimeInterface::grp_hdl_t handle = 0;
            table(c, sw.mt_act_prof_create_group(0, c.name, &handle));
            break;
        }
        case Op::ACT_PROF_DELETE_GROUP:
            table(c, sw.mt_act_prof_delete_group(0, c.name, group(c.numbers[0])));
            break;
        case Op::ACT_PROF_ADD_MEMBER_TO_GROUP:
            table(c,
                  sw.mt_act_prof_add_member_to_group(0,
                                                     c.name,
                                                     member(c.numbers[0]),
                                                     group(c.numbers[1])));
            break;
        case Op::ACT_PROF_REMOVE_MEMBER_FROM_GROUP:
            table(c,
                  sw.mt_act_prof_remove_member_from_group(0,
                                                          c.name,
                                                          member(c.numbers[0]),
                                                          group(c.numbers[1])));
            break;
        case Op::INDIRECT_ADD: {
            bm::entry_handle_t handle = 0;
            table(c,
                  sw.mt_indirect_add_entry(0,
                                           c.name,
                                           c.key,
                                           member(c.numbers[0]),
                                           &handle,
                                           i32(c.numbers[1])));
            break;
        }
        case Op::INDIRECT_WS_ADD: {
            bm::entry_handle_t handle = 0;
            table(c,
                  sw.mt_indirect_ws_add_entry(0,
                                              c.name,
                                              c.key,
                                              group(c.numbers[0]),
                                              &handle,
                                              i32(c.numbers[1])));
            break;
        }
        case Op::INDIRECT_DELETE:
            table(c, sw.mt_indirect_delete_entry(0, c.name, entry(c.numbers[0])));
            break;
        case Op::INDIRECT_SET_DEFAULT_MEMBER:
            table(c, sw.mt_indirect_set_default_member(0, c.name, member(c.numbers[0])));
            break;
        case Op::INDIRECT_WS_SET_DEFAULT_GROUP:
            table(c, sw.mt_indirect_ws_set_default_group(0, c.name, group(c.numbers[0])));
            break;
        case Op::INDIRECT_RESET_DEFAULT:
            table(c, sw.mt_indirect_reset_default_entry(0, c.name));
            break;
        case Op::MC_MGRP_DESTROY:
            multicast(
                c,
                pre->mc_mgrp_destroy(static_cast<bm::McSimplePre::mgrp_hdl_t>(i32(c.numbers[0]))));
            break;
        case Op::MC_NODE_UPDATE:
            multicast(c,
                      pre->mc_node_update(static_cast<bm::McSimplePre::l1_hdl_t>(i32(c.numbers[0])),
                                          bm::McSimplePre::PortMap(c.ports),
                                          bm::McSimplePre::LagMap(c.lags)));
            break;
        case Op::MC_NODE_DISSOCIATE:
            multicast(
                c,
                pre->mc_node_dissociate(static_cast<bm::McSimplePre::mgrp_hdl_t>(i32(c.numbers[0])),
                                        static_cast<bm::McSimplePre::l1_hdl_t>(i32(c.numbers[1]))));
            break;
        case Op::MC_NODE_DESTROY:
            try
            {
                multicast(c,
                          pre->mc_node_destroy(
                              static_cast<bm::McSimplePre::l1_hdl_t>(i32(c.numbers[0]))));
            }
            catch (const std::exception& e)
            {
                // BMv2 1.15.9 throws std::out_of_range for a node whose group
                // mc_mgrp_destroy removed (the node stays associated with it),
                // and changes nothing. The Thrift call then fails with this
                // message, and the CLI ends here, as P4SwitchCore reports.
                report(c.line,
                       CliName(m_target.cli) +
                           " stopped here, the rest of the file is skipped: "
                           "thrift.Thrift.TApplicationException: " +
                           e.what());
                return true;
            }
            break;
        case Op::REGISTER_RESET: {
            auto rc = sw.register_reset(0, c.name);
            if (rc != bm::Register::RegisterErrorCode::SUCCESS)
            {
                fail(c, RegisterError(rc));
            }
            break;
        }
        case Op::COUNTER_RESET: {
            auto rc = sw.reset_counters(0, c.name);
            if (rc != bm::Counter::CounterErrorCode::SUCCESS)
            {
                fail(c, CounterError(rc));
            }
            break;
        }
        case Op::TABLE_COUNTER_RESET:
            table(c, sw.mt_reset_counters(0, c.name));
            break;
        case Op::TABLE_ADD: {
            bm::ActionData data;
            for (const std::string& d : c.data)
            {
                data.push_back_action_data(d.data(), static_cast<int>(d.size()));
            }
            bm::entry_handle_t handle = 0;
            bm::MatchErrorCode rc = sw.mt_add_entry(0,
                                                    c.name,
                                                    c.key,
                                                    c.action,
                                                    std::move(data),
                                                    &handle,
                                                    i32(c.numbers[0]));
            if (rc != bm::MatchErrorCode::SUCCESS)
            {
                fail(c, TableError(rc));
            }
            break;
        }
        case Op::TABLE_SET_DEFAULT: {
            bm::ActionData data;
            for (const std::string& d : c.data)
            {
                data.push_back_action_data(d.data(), static_cast<int>(d.size()));
            }
            bm::MatchErrorCode rc = sw.mt_set_default_action(0, c.name, c.action, std::move(data));
            if (rc != bm::MatchErrorCode::SUCCESS)
            {
                fail(c, TableError(rc));
            }
            break;
        }
        case Op::TABLE_SET_TIMEOUT: {
            bm::MatchErrorCode rc =
                sw.mt_set_entry_ttl(0,
                                    c.name,
                                    static_cast<bm::entry_handle_t>(i32(c.numbers[0])),
                                    static_cast<unsigned int>(i32(c.numbers[1])));
            if (rc != bm::MatchErrorCode::SUCCESS)
            {
                fail(c, TableError(rc));
            }
            break;
        }
        case Op::MC_MGRP_CREATE: {
            bm::McSimplePre::mgrp_hdl_t handle = 0;
            auto rc = pre->mc_mgrp_create(static_cast<bm::McSimplePre::mgrp_t>(i32(c.numbers[0])),
                                          &handle);
            if (rc != bm::McSimplePre::SUCCESS)
            {
                fail(c, PreError(rc));
            }
            break;
        }
        case Op::MC_NODE_CREATE: {
            bm::McSimplePre::l1_hdl_t handle = 0;
            auto rc = pre->mc_node_create(static_cast<bm::McSimplePre::rid_t>(i32(c.numbers[0])),
                                          bm::McSimplePre::PortMap(c.ports),
                                          bm::McSimplePre::PortMap(c.lags),
                                          &handle);
            if (rc != bm::McSimplePre::SUCCESS)
            {
                fail(c, PreError(rc));
            }
            break;
        }
        case Op::MC_NODE_ASSOCIATE: {
            auto rc =
                pre->mc_node_associate(static_cast<bm::McSimplePre::mgrp_hdl_t>(i32(c.numbers[0])),
                                       static_cast<bm::McSimplePre::l1_hdl_t>(i32(c.numbers[1])));
            if (rc != bm::McSimplePre::SUCCESS)
            {
                fail(c, PreError(rc));
            }
            break;
        }
        case Op::MC_SET_LAG_MEMBERSHIP: {
            auto rc = pre->mc_set_lag_membership(
                static_cast<bm::McSimplePreLAG::lag_id_t>(static_cast<int16_t>(c.numbers[0])),
                bm::McSimplePre::PortMap(c.ports));
            if (rc != bm::McSimplePre::SUCCESS)
            {
                fail(c, PreError(rc));
            }
            break;
        }
        case Op::MIRRORING_ADD:
        case Op::MIRRORING_ADD_MC: {
            P4SwitchCore::MirroringSessionConfig session{};
            if (c.op == Op::MIRRORING_ADD)
            {
                session.egress_port = static_cast<uint32_t>(i32(c.numbers[1]));
                session.egress_port_valid = true;
            }
            else
            {
                session.mgid = static_cast<unsigned int>(i32(c.numbers[1]));
                session.mgid_valid = true;
            }
            // As in the handlers, an ID out of range adds no session and no error
            core.AddMirroringSession(i32(c.numbers[0]), session);
            break;
        }
        case Op::MIRRORING_DELETE:
            if (!core.DeleteMirroringSession(i32(c.numbers[0])))
            {
                fail(c, "Invalid mirroring operation (SESSION_NOT_FOUND)");
            }
            break;
        case Op::QUEUE_DEPTH:
        case Op::QUEUE_RATE: {
            auto set = [&](auto* target) {
                const size_t n = c.numbers.size();
                const bool rate = (c.op == Op::QUEUE_RATE);
                const uint64_t pps = static_cast<uint64_t>(c.numbers[0]);
                const size_t depth = static_cast<uint32_t>(i32(c.numbers[0]));
                if (n == 3)
                {
                    rate ? target->SetEgressPriorityQueueRate(size(c.numbers[1]),
                                                              size(c.numbers[2]),
                                                              pps)
                         : target->SetEgressPriorityQueueDepth(size(c.numbers[1]),
                                                               size(c.numbers[2]),
                                                               depth);
                }
                else if (n == 2)
                {
                    rate ? target->SetEgressQueueRate(size(c.numbers[1]), pps)
                         : target->SetEgressQueueDepth(size(c.numbers[1]), depth);
                }
                else
                {
                    rate ? target->SetAllEgressQueueRates(pps)
                         : target->SetAllEgressQueueDepths(depth);
                }
            };
            if (v1model)
            {
                set(v1model);
            }
            else if (psa)
            {
                set(psa);
            }
            break;
        }
        case Op::METER_ARRAY_SET_RATES: {
            auto rc = sw.meter_array_set_rates(0, c.name, c.rates);
            if (rc != bm::Meter::MeterErrorCode::SUCCESS)
            {
                fail(c, MeterError(rc));
            }
            break;
        }
        case Op::METER_SET_RATES: {
            auto rc = sw.meter_set_rates(0, c.name, size(c.numbers[0]), c.rates);
            if (rc != bm::Meter::MeterErrorCode::SUCCESS)
            {
                fail(c, MeterError(rc));
            }
            break;
        }
        case Op::TABLE_METER_SET_RATES: {
            bm::MatchErrorCode rc =
                sw.mt_set_meter_rates(0,
                                      c.name,
                                      static_cast<bm::entry_handle_t>(i32(c.numbers[0])),
                                      c.rates);
            if (rc != bm::MatchErrorCode::SUCCESS)
            {
                fail(c, TableError(rc));
            }
            break;
        }
        case Op::REGISTER_WRITE: {
            auto rc = sw.register_write(0, c.name, size(c.numbers[0]), bm::Data(c.numbers[1]));
            if (rc != bm::Register::RegisterErrorCode::SUCCESS)
            {
                fail(c, RegisterError(rc));
            }
            break;
        }
        case Op::COUNTER_WRITE: {
            auto rc = sw.write_counters(0,
                                        c.name,
                                        size(c.numbers[0]),
                                        static_cast<uint64_t>(c.numbers[2]),
                                        static_cast<uint64_t>(c.numbers[1]));
            if (rc != bm::Counter::CounterErrorCode::SUCCESS)
            {
                fail(c, CounterError(rc));
            }
            break;
        }
        case Op::TABLE_COUNTER_WRITE: {
            bm::MatchErrorCode rc =
                sw.mt_write_counters(0,
                                     c.name,
                                     static_cast<bm::entry_handle_t>(i32(c.numbers[0])),
                                     static_cast<uint64_t>(c.numbers[2]),
                                     static_cast<uint64_t>(c.numbers[1]));
            if (rc != bm::MatchErrorCode::SUCCESS)
            {
                fail(c, TableError(rc));
            }
            break;
        }
        case Op::RESET_STATE:
            // P4SwitchCore's, as the Thrift handler calls it
            sw.reset_state();
            break;
        case Op::PVS_ADD:
        case Op::PVS_REMOVE: {
            const std::string& value = c.data.at(0);
            bm::ByteContainer bytes(value.data(), value.size());
            auto rc = (c.op == Op::PVS_ADD) ? sw.parse_vset_add(0, c.name, bytes)
                                            : sw.parse_vset_remove(0, c.name, bytes);
            if (rc != bm::ParseVSet::ErrorCode::SUCCESS)
            {
                fail(c, ParseVSetError(rc));
            }
            break;
        }
        case Op::PVS_GET:
        case Op::PVS_CLEAR: {
            std::vector<bm::ByteContainer> values;
            auto rc = (c.op == Op::PVS_GET) ? sw.parse_vset_get(0, c.name, &values)
                                            : sw.parse_vset_clear(0, c.name);
            if (rc != bm::ParseVSet::ErrorCode::SUCCESS)
            {
                fail(c, ParseVSetError(rc));
            }
            break;
        }
        case Op::CRC16_PARAMETERS:
        case Op::CRC32_PARAMETERS: {
            // The handlers cast the i16 (i32) of the call to the unsigned type
            auto config = [&c](auto* crc) {
                using T = std::remove_reference_t<decltype(crc->polynomial)>;
                using Signed = std::make_signed_t<T>;
                crc->polynomial = static_cast<T>(static_cast<Signed>(c.numbers[0]));
                crc->initial_remainder = static_cast<T>(static_cast<Signed>(c.numbers[1]));
                crc->final_xor_value = static_cast<T>(static_cast<Signed>(c.numbers[2]));
                crc->data_reflected = c.numbers[3] != 0;
                crc->remainder_reflected = c.numbers[4] != 0;
            };
            bm::CustomCrcErrorCode rc;
            if (c.op == Op::CRC16_PARAMETERS)
            {
                bm::CustomCrcMgr<uint16_t>::crc_config_t crc{};
                config(&crc);
                rc = sw.set_crc16_custom_parameters(0, c.name, crc);
            }
            else
            {
                bm::CustomCrcMgr<uint32_t>::crc_config_t crc{};
                config(&crc);
                rc = sw.set_crc32_custom_parameters(0, c.name, crc);
            }
            if (rc != bm::CustomCrcErrorCode::SUCCESS)
            {
                fail(c, CrcError(static_cast<int>(rc)));
            }
            break;
        }
        case Op::NODE_RATES:
        case Op::NODE_LIMITS: {
            Ptr<P4PifoTreeScheduler> tree =
                DynamicCast<P4PifoTreeScheduler>(core.GetQueueScheduler());
            if (!tree)
            {
                fail(c, "Error: the switch has no PIFO tree (QueueScheduler P4PifoTreeScheduler)");
                break;
            }
            const std::string error =
                (c.op == Op::NODE_RATES) ? tree->SetNodeRates(c.name) : tree->SetNodeLimits(c.name);
            if (!error.empty())
            {
                fail(c, "Error: " + error);
            }
            break;
        }
        case Op::NONE:
            break;
        case Op::TABLE_NUM_ENTRIES: {
            size_t entries = 0;
            table(c, sw.mt_get_num_entries(0, c.name, &entries));
            break;
        }
        case Op::TABLE_DUMP: {
            // bm_mt_get_default_entry(): no default entry is no error
            bm::MatchErrorCode rc = bm::MatchErrorCode::SUCCESS;
            switch (sw.mt_get_type(0, c.name))
            {
            case bm::MatchTableType::NONE:
                break;
            case bm::MatchTableType::SIMPLE: {
                bm::MatchTable::Entry e;
                rc = sw.mt_get_default_entry(0, c.name, &e);
                break;
            }
            case bm::MatchTableType::INDIRECT: {
                bm::MatchTableIndirect::Entry e;
                rc = sw.mt_indirect_get_default_entry(0, c.name, &e);
                break;
            }
            case bm::MatchTableType::INDIRECT_WS: {
                bm::MatchTableIndirectWS::Entry e;
                rc = sw.mt_indirect_ws_get_default_entry(0, c.name, &e);
                break;
            }
            }
            if (rc != bm::MatchErrorCode::NO_DEFAULT_ENTRY)
            {
                table(c, rc);
            }
            break;
        }
        case Op::TABLE_GET_ENTRY:
        case Op::TABLE_GET_ENTRY_FROM_KEY: {
            // bm_mt_get_entry(), bm_mt_get_entry_from_key()
            const bool key = (c.op == Op::TABLE_GET_ENTRY_FROM_KEY);
            const int priority = key ? i32(c.numbers[0]) : 0;
            bm::MatchErrorCode rc = bm::MatchErrorCode::SUCCESS;
            switch (sw.mt_get_type(0, c.name))
            {
            case bm::MatchTableType::NONE:
                break;
            case bm::MatchTableType::SIMPLE: {
                bm::MatchTable::Entry e;
                rc = key ? sw.mt_get_entry_from_key(0, c.name, c.key, &e, priority)
                         : sw.mt_get_entry(0, c.name, entry(c.numbers[0]), &e);
                break;
            }
            case bm::MatchTableType::INDIRECT: {
                bm::MatchTableIndirect::Entry e;
                rc = key ? sw.mt_indirect_get_entry_from_key(0, c.name, c.key, &e, priority)
                         : sw.mt_indirect_get_entry(0, c.name, entry(c.numbers[0]), &e);
                break;
            }
            case bm::MatchTableType::INDIRECT_WS: {
                bm::MatchTableIndirectWS::Entry e;
                rc = key ? sw.mt_indirect_ws_get_entry_from_key(0, c.name, c.key, &e, priority)
                         : sw.mt_indirect_ws_get_entry(0, c.name, entry(c.numbers[0]), &e);
                break;
            }
            }
            table(c, rc);
            break;
        }
        case Op::ACT_PROF_GET_MEMBER: {
            bm::ActionProfile::Member m;
            table(c, sw.mt_act_prof_get_member(0, c.name, member(c.numbers[0]), &m));
            break;
        }
        case Op::ACT_PROF_GET_GROUP: {
            bm::ActionProfile::Group g;
            table(c, sw.mt_act_prof_get_group(0, c.name, group(c.numbers[0]), &g));
            break;
        }
        case Op::COUNTER_READ: {
            bm::MatchTableAbstract::counter_value_t bytes = 0;
            bm::MatchTableAbstract::counter_value_t packets = 0;
            auto rc = sw.read_counters(0, c.name, size(c.numbers[0]), &bytes, &packets);
            if (rc != bm::Counter::CounterErrorCode::SUCCESS)
            {
                fail(c, CounterError(rc));
            }
            break;
        }
        case Op::TABLE_COUNTER_READ: {
            bm::MatchTableAbstract::counter_value_t bytes = 0;
            bm::MatchTableAbstract::counter_value_t packets = 0;
            table(c, sw.mt_read_counters(0, c.name, entry(c.numbers[0]), &bytes, &packets));
            break;
        }
        case Op::REGISTER_READ: {
            bm::Data value;
            auto rc = sw.register_read(0, c.name, size(c.numbers[0]), &value);
            if (rc != bm::Register::RegisterErrorCode::SUCCESS)
            {
                fail(c, RegisterError(rc));
            }
            break;
        }
        case Op::REGISTER_READ_ALL:
            // The handler takes an empty array for an unknown name
            if (sw.register_read_all(0, c.name).empty())
            {
                fail(c, RegisterError(bm::Register::RegisterErrorCode::INVALID_REGISTER_NAME));
            }
            break;
        case Op::METER_GET_RATES: {
            std::vector<bm::Meter::rate_config_t> rates;
            auto rc = sw.meter_get_rates(0, c.name, size(c.numbers[0]), &rates);
            if (rc != bm::Meter::MeterErrorCode::SUCCESS)
            {
                fail(c, MeterError(rc));
            }
            break;
        }
        case Op::TABLE_METER_GET_RATES: {
            std::vector<bm::Meter::rate_config_t> rates;
            table(c, sw.mt_get_meter_rates(0, c.name, entry(c.numbers[0]), &rates));
            break;
        }
        case Op::MIRRORING_GET: {
            P4SwitchCore::MirroringSessionConfig session{};
            if (!core.GetMirroringSession(i32(c.numbers[0]), &session))
            {
                fail(c, "Invalid mirroring operation (SESSION_NOT_FOUND)");
            }
            break;
        }
        }
    }
    return failed;
}

} // namespace ns3
