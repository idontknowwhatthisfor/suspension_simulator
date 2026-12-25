// A small table of numbers that can be printed in columns or saved as CSV.
#pragma once

#include <string>
#include <vector>

namespace susp {

struct Column {
  std::string csvName;           // "camber_deg"
  std::vector<std::string> head;  // lines shown above the column when printed
  int decimals = 2;
  std::vector<double> values;    // NaN means "not applicable"
};

std::string formatTable(const std::vector<Column>& columns);

// Throws std::runtime_error when the file cannot be written.
void writeCsv(const std::string& path, const std::vector<Column>& columns);

}  // namespace susp
