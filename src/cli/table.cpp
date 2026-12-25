#include "cli/table.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>

namespace susp {

namespace {

std::string cell(double value, int decimals, const char* missing) {
  if (std::isnan(value)) return missing;
  char text[64];
  // Avoid printing "-0.00".
  const double rounded = std::abs(value) < 0.5 * std::pow(10.0, -decimals) ? 0.0 : value;
  std::snprintf(text, sizeof text, "%.*f", decimals, rounded);
  return text;
}

}  // namespace

std::string formatTable(const std::vector<Column>& columns) {
  size_t headLines = 0, rows = 0;
  for (const auto& c : columns) {
    headLines = std::max(headLines, c.head.size());
    rows = std::max(rows, c.values.size());
  }
  std::vector<std::string> lines(headLines + rows);
  for (const auto& c : columns) {
    std::vector<std::string> cells(headLines - c.head.size(), "");
    cells.insert(cells.end(), c.head.begin(), c.head.end());
    for (double v : c.values) cells.push_back(cell(v, c.decimals, "-"));
    size_t width = 0;
    for (const auto& text : cells) width = std::max(width, text.size());
    for (size_t i = 0; i < cells.size(); ++i) {
      lines[i] += "  " + std::string(width - cells[i].size(), ' ') + cells[i];
    }
  }
  std::string out;
  for (const auto& line : lines) out += line + "\n";
  return out;
}

void writeCsv(const std::string& path, const std::vector<Column>& columns) {
  const std::unique_ptr<std::FILE, int (*)(std::FILE*)> file(std::fopen(path.c_str(), "w"),
                                                             &std::fclose);
  if (!file) throw std::runtime_error("cannot write to '" + path + "'");
  size_t rows = 0;
  std::string line;
  for (const auto& c : columns) {
    line += (line.empty() ? "" : ",") + c.csvName;
    rows = std::max(rows, c.values.size());
  }
  std::fprintf(file.get(), "%s\n", line.c_str());
  for (size_t r = 0; r < rows; ++r) {
    for (size_t c = 0; c < columns.size(); ++c) {
      const std::string text = cell(columns[c].values[r], 6, "");
      std::fprintf(file.get(), "%s%s", c ? "," : "", text.c_str());
    }
    std::fputc('\n', file.get());
  }
  if (std::ferror(file.get())) throw std::runtime_error("cannot write to '" + path + "'");
}

}  // namespace susp
