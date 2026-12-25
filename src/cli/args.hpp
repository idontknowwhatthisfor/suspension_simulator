// Minimal command-line parsing: words, "--name value" options and "--name" flags.
#pragma once

#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace susp {

// A mistake in how the program was called. Shown to the user, exit code 2.
struct UsageError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

class Args {
 public:
  // `options` take a value, `flags` do not. Anything else starting with -- is an error.
  Args(const std::vector<std::string>& words, const std::vector<std::string>& options,
       const std::vector<std::string>& flags);

  const std::vector<std::string>& positional() const { return positional_; }
  bool flag(const std::string& name) const { return values_.count(name) > 0; }
  std::optional<std::string> text(const std::string& name) const;
  std::optional<double> number(const std::string& name) const;
  // "-80:80" as a pair.
  std::optional<std::pair<double, double>> range(const std::string& name) const;

 private:
  std::vector<std::string> positional_;
  std::map<std::string, std::string> values_;
};

}  // namespace susp
