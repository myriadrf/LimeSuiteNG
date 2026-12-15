#include "limesuiteng/DeviceHandle.h"
#include <cctype>
#include <string>
#include <map>

using namespace lime;
using namespace std::literals::string_literals;

/*******************************************************************
 * String parsing helpers
 ******************************************************************/
static std::string_view trim(const std::string_view s)
{
    std::string_view out = s;
    while (!out.empty() && std::isspace(out[0]))
        out = out.substr(1);
    while (!out.empty() && std::isspace(out[out.size() - 1]))
        out = out.substr(0, out.size() - 1);
    return out;
}

// Parses "[name][, key=value]...": comma-separated fields, a first field without '=' is the name
static std::map<std::string, std::string> argsToMap(const std::string_view args)
{
    std::map<std::string, std::string> kwmap;

    size_t begin = 0;
    for (bool first = true; begin <= args.size(); first = false)
    {
        size_t end = args.find(',', begin);
        if (end == std::string_view::npos)
            end = args.size();
        const std::string_view field = trim(args.substr(begin, end - begin));
        begin = end + 1;

        const size_t separator = field.find('=');
        if (separator == std::string_view::npos)
        {
            if (first && !field.empty())
                kwmap["name"s] = std::string{ field };
            continue;
        }

        const std::string_view key = trim(field.substr(0, separator));
        if (!key.empty())
            kwmap[std::string{ key }] = std::string{ trim(field.substr(separator + 1)) };
    }

    return kwmap;
}

/*******************************************************************
 * Connection handle implementation
 ******************************************************************/
DeviceHandle::DeviceHandle()
    : media()
    , name()
    , addr()
    , serial()
{
}

DeviceHandle::DeviceHandle(const std::string& args)
    : media()
    , name()
    , addr()
    , serial()
{
    auto kwmap = argsToMap(args); // Serialize() writes the name without its key
    if (kwmap.count("media"s) != 0)
        media = kwmap.at("media"s);
    if (kwmap.count("name"s) != 0)
        name = kwmap.at("name"s);
    if (kwmap.count("addr"s) != 0)
        addr = kwmap.at("addr"s);
    if (kwmap.count("serial"s) != 0)
        serial = kwmap.at("serial"s);
}

std::string DeviceHandle::Serialize(void) const
{
    std::string out = ""s;
    if (!name.empty())
        out += name;
    if (!media.empty())
        out += ", media="s + media;
    if (!addr.empty())
        out += ", addr="s + addr;
    if (!serial.empty())
        out += ", serial="s + serial;

    return out;
}

std::string DeviceHandle::ToString(void) const
{
    //name and media format
    std::string out(name);
    if (!media.empty())
        out += " ["s + media + "]"s;

    // Remove leading zeros for a displayable serial
    std::string_view trimmedSerial{ serial };
    while (!trimmedSerial.empty() && trimmedSerial.at(0) == '0')
        trimmedSerial = trimmedSerial.substr(1);

    if (!trimmedSerial.empty())
        out += " "s + std::string{ trimmedSerial };

    //backup condition if we are empty somehow
    if (out.empty())
        out = Serialize();

    return out;
}

bool DeviceHandle::IsEqualIgnoringEmpty(const DeviceHandle& hint) const
{
    if (!hint.media.empty() && media.find(hint.media) == std::string::npos)
    {
        return false;
    }

    if (!hint.name.empty() && name.find(hint.name) == std::string::npos)
    {
        return false;
    }

    if (!hint.addr.empty() && addr.find(hint.addr) == std::string::npos)
    {
        return false;
    }

    if (!hint.serial.empty() && serial.find(hint.serial) == std::string::npos)
    {
        return false;
    }

    return true;
}

bool operator==(const DeviceHandle& lhs, const DeviceHandle& rhs)
{
    return lhs.Serialize() == rhs.Serialize();
}
