#include "GPIO.h"

#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/Logger.h"

#include <assert.h>
#include <fstream>
#include <stdint.h>
#include <string>

#include "INI.h"

using namespace std::literals::string_literals;
using namespace std::literals::string_view_literals;

namespace lime {

GPIO_Interface::GPIO_Interface(lime::SDRDevice* parent, const std::vector<GPIO>& pins)
    : parent(parent)
    , pins(pins)
{
    uint32_t maxIndex = 0;
    for (const auto& pin : pins)
    {
        if (pin.id > maxIndex)
            maxIndex = pin.id;
    }
    values.resize(maxIndex / 8 + (maxIndex % 8 ? 1 : 0));
}

void GPIO_Interface::SetValue(uint32_t id, uint32_t value)
{
    uint8_t mask = 1 << (id % 8);
    values[id / 8] &= ~mask;
    values[id / 8] |= (value != 0 ? mask : 0);
}

uint32_t GPIO_Interface::GetValue(uint32_t id)
{
    return (values[id / 8] >> (id % 8)) & 1;
}

std::vector<GPIO> GPIO_Interface::GetPins() const
{
    return pins;
}

OpStatus GPIO_Interface::WriteAll()
{
    assert(parent);
    return parent->GPIOWrite(values.data(), values.size());
}

OpStatus GPIO_Interface::ReadAll()
{
    assert(parent);
    return parent->GPIORead(values.data(), values.size());
}

std::vector<GPIO_Group> GPIO_Interface::GetGrouping() const
{
    return groups;
}

void GPIO_Interface::SetGrouping(const std::vector<GPIO_Group>& grouping)
{
    groups = grouping;
}

OpStatus GPIO_Interface::LoadFile(const std::string& filename)
{
    std::ifstream f(filename);
    if (f.good() == false) //file not found
    {
        f.close();
        return ReportError(OpStatus::FileNotFound, "File not found: " + filename);
    }
    f.close();

    OpStatus status;
    INI parser(filename, true);
    if (parser.select("gpio_pins"s) == false)
        return OpStatus::Error;

    for (const auto& pair : parser["gpio_pins"s])
    {
        int32_t pin = 0;
        int32_t value = 0;

        sscanf(pair.first.c_str(), "%d", &pin);
        sscanf(pair.second.c_str(), "%d", &value);
        SetValue(pin, value);
    }
    return WriteAll();
}

OpStatus GPIO_Interface::SaveFile(const std::string& filename)
{
    OpStatus status = ReadAll();
    if (status != OpStatus::Success)
        return status;

    std::ofstream fout;
    fout.open(filename);
    fout << "[gpio_pins]"sv << std::endl;

    for (const auto& pin : pins)
    {
        fout << pin.id << "="sv << GetValue(pin.id) << " //"sv << pin.name << std::endl;
    }
    fout.close();
    return OpStatus::Success;
}

} // namespace lime
