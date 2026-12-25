// Collects problems found in input files, so one run can report all of them.
#pragma once

#include <string>
#include <string_view>
#include <vector>

namespace susp {

struct Diagnostic {
  enum class Severity { Error, Warning };
  Severity severity = Severity::Error;
  std::string file;
  int line = 0;  // 1-based; 0 when the problem has no single line
  std::string message;

  std::string toString() const;  // "car.yaml:12: error: ..."
};

class Diagnostics {
 public:
  void error(const std::string& file, int line, std::string message);
  void warning(const std::string& file, int line, std::string message);

  const std::vector<Diagnostic>& all() const { return items_; }
  int errorCount() const;
  int warningCount() const { return static_cast<int>(items_.size()) - errorCount(); }
  bool hasErrors() const { return errorCount() > 0; }

  // One line per problem, ordered by file and line.
  std::string toString() const;

 private:
  std::vector<Diagnostic> items_;
};

// The candidate spelled most like `word`, or "" when nothing is close.
std::string closestMatch(std::string_view word, const std::vector<std::string>& candidates);

// " (did you mean 'x'?)", or "" when nothing is close.
std::string didYouMean(std::string_view word, const std::vector<std::string>& candidates);

// "a, b, c"
std::string joinNames(const std::vector<std::string>& names);

}  // namespace susp
