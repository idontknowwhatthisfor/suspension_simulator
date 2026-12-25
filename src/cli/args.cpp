#include "cli/args.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "core/diagnostics.hpp"

namespace susp {

namespace {

bool contains(const std::vector<std::string>& list, const std::string& item) {
  return std::find(list.begin(), list.end(), item) != list.end();
}

std::optional<double> toNumber(const std::string& s) {
  char* end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (s.empty() || end != s.c_str() + s.size() || !std::isfinite(v)) return std::nullopt;
  return v;
}

}  // namespace

Args::Args(const std::vector<std::string>& words, const std::vector<std::string>& options,
           const std::vector<std::string>& flags) {
  for (size_t i = 0; i < words.size(); ++i) {
    const std::string& word = words[i];
    if (word.rfind("--", 0) != 0) {
      positional_.push_back(word);
      continue;
    }
    std::string name = word.substr(2);
    std::optional<std::string> value;
    if (const size_t eq = name.find('='); eq != std::string::npos) {
      value = name.substr(eq + 1);
      name = name.substr(0, eq);
    }
    if (contains(flags, name)) {
      if (value) throw UsageError("--" + name + " does not take a value");
      values_[name] = "";
    } else if (contains(options, name)) {
      if (!value) {
        if (i + 1 >= words.size()) throw UsageError("--" + name + " needs a value");
        value = words[++i];
      }
      values_[name] = *value;
    } else {
      std::vector<std::string> all = options;
      all.insert(all.end(), flags.begin(), flags.end());
      throw UsageError("unknown option --" + name + didYouMean(name, all));
    }
  }
}

std::optional<std::string> Args::text(const std::string& name) const {
  const auto it = values_.find(name);
  return it == values_.end() ? std::nullopt : std::optional(it->second);
}

std::optional<double> Args::number(const std::string& name) const {
  const auto value = text(name);
  if (!value) return std::nullopt;
  const auto n = toNumber(*value);
  if (!n) throw UsageError("--" + name + " needs a number, not '" + *value + "'");
  return n;
}

std::optional<std::pair<double, double>> Args::range(const std::string& name) const {
  const auto value = text(name);
  if (!value) return std::nullopt;
  const size_t colon = value->find(':');
  if (colon != std::string::npos) {
    const auto a = toNumber(value->substr(0, colon)), b = toNumber(value->substr(colon + 1));
    if (a && b && *a < *b) return std::pair(*a, *b);
  }
  throw UsageError("--" + name + " needs a range such as -80:80, not '" + *value + "'");
}

}  // namespace susp
