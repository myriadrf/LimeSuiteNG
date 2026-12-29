#include "limesuiteng/RFSOCDescriptor.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace lime {

double AntennaResponse::Evaluate(double frequency_Hz) const
{
    if (coefficients.empty() || !(frequency_Hz >= coverage.min && frequency_Hz <= coverage.max))
        return std::numeric_limits<double>::quiet_NaN();

    const double x = 2 * std::log(frequency_Hz / domain.min) / std::log(domain.max / domain.min) - 1;
    // Clenshaw's recurrence
    double b1 = 0;
    double b2 = 0;
    for (size_t i = coefficients.size() - 1; i > 0; --i)
    {
        const double b0 = coefficients[i] + 2 * x * b1 - b2;
        b2 = b1;
        b1 = b0;
    }
    return coefficients[0] + x * b1 - b2;
}

static int SelectByResponse(
    const std::vector<std::string>& paths, const std::unordered_map<std::string, AntennaResponse>& responses, double frequency)
{
    int best = -1;
    double bestLevel = 0;
    for (size_t i = 0; i < paths.size(); ++i)
    {
        const auto response = responses.find(paths[i]);
        if (response == responses.end())
            continue;
        const double level = response->second.Evaluate(frequency);
        if (std::isnan(level) || (best >= 0 && level <= bestLevel))
            continue;
        best = static_cast<int>(i);
        bestLevel = level;
    }
    return best;
}

static int SelectByRange(
    const std::vector<std::string>& paths, const std::unordered_map<std::string, Range<double>>& ranges, double frequency)
{
    int best = -1;
    bool bestContains = false;
    double bestScore = 0; // span when containing, distance otherwise; lower is better
    for (size_t i = 0; i < paths.size(); ++i)
    {
        const auto range = ranges.find(paths[i]);
        if (range == ranges.end())
            continue;
        const Range<double>& r = range->second;
        const bool contains = frequency >= r.min && frequency <= r.max;
        const double score = contains ? r.max - r.min : std::min(std::fabs(frequency - r.min), std::fabs(frequency - r.max));
        if (best < 0 || (contains && !bestContains) || (contains == bestContains && score < bestScore))
        {
            best = static_cast<int>(i);
            bestContains = contains;
            bestScore = score;
        }
    }
    return best;
}

int RFSOCDescriptor::SelectAntenna(TRXDir dir, double frequency_Hz) const
{
    const auto paths = pathNames.find(dir);
    if (paths == pathNames.end())
        return -1;

    const auto responses = antennaResponse.find(dir);
    if (responses != antennaResponse.end())
    {
        const int path = SelectByResponse(paths->second, responses->second, frequency_Hz);
        if (path >= 0)
            return path;
    }

    const auto ranges = antennaRange.find(dir);
    return ranges != antennaRange.end() ? SelectByRange(paths->second, ranges->second, frequency_Hz) : -1;
}

} // namespace lime
