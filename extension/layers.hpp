// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ugp {

// Preserve the 10 cm horizontal columns used by the planner. Each bit covers
// a closed 5 mm vertical interval. A closed query at a boundary checks both
// adjacent intervals. The storage is allocated only in the layered mode.
class VerticalLayers {
 public:
  static constexpr double step() { return .005; }
  struct Range { int first, last; };
  void init(int columns, double origin, int levels) {
    origin_=origin;
    count_=levels*20;
    words_=(count_+63)/64;
    data_.resize(columns*words_);
  }

  Range range(double lo, double hi) const {
    const int first=static_cast<int>(std::floor((lo-origin_-1.e-9)/step()));
    const int last=static_cast<int>(std::floor((hi-origin_+1.e-9)/step()));
    return {std::max(first,0),std::min(last,count_-1)};
  }

  void insert(int col, const Range &r) {
    auto row=data_.data()+col*words_;
    if (r.first>r.last) return;
    const int a=r.first/64, b=r.last/64;
    const auto left=~uint64_t(0)<<(r.first%64);
    const auto right=~uint64_t(0)>>(63-r.last%64);
    if (a==b) {
      row[a] |= left & right;
    } else {
      row[a] |= left;
      for (int w=a+1;w<b;++w) row[w]=~uint64_t(0);
      row[b] |= right;
    }
  }

  bool clear(int col, const Range &r) const {
    if (r.first>r.last) return false;
    auto row=data_.data()+col*words_;
    const int a=r.first/64, b=r.last/64;
    const auto left=~uint64_t(0)<<(r.first%64);
    const auto right=~uint64_t(0)>>(63-r.last%64);
    if (a==b) return !(row[a] & left & right);
    if ((row[a] & left) || (row[b] & right)) return false;
    for (int w=a+1;w<b;++w) if (row[w]) return false;
    return true;
  }

 private:
  double origin_=0.;
  int count_=0,words_=0;
  std::vector<uint64_t> data_;
};

}  // namespace ugp
