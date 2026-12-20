// SPDX-License-Identifier: GPL-3.0-only
// Offline diagnostic. Replay saved reference states against every obstacle
// in an archived map. No ROS publishers, subscribers or online state.
#include "terminal.hpp"
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace ugp;

int main() {
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  std::string header;
  if (!std::getline(std::cin,header)) return 2;
  Vec size, goal;
  size_t n;
  std::istringstream source(header);
  if (!(source>>n>>size.x()>>size.y()>>size.z()>>goal.x()>>goal.y()>>goal.z()) ||
      !n || n>10000000) return 2;
  TerminalCloud cloud(Vec(-.5*size.x(),-.5*size.y(),-.01),size);
  for(size_t i=0; i<n; ++i) {
    float q[3];
    if (!std::cin.read(reinterpret_cast<char *>(q),sizeof(q))) return 2;
    cloud.insert(Vec(q[0],q[1],q[2]));
  }
  std::cout << std::setprecision(17);
  bend::Start s;
  while (std::cin>>s.p.x()>>s.p.y()>>s.p.z()>>s.v.x()>>s.v.y()>>s.v.z()
                 >>s.a.x()>>s.a.y()>>s.a.z()) {
    Controls q;
    double h;
    if (!cloud.fit(s,goal,9.,q,h)) {
      std::cout<<"0\n";
      continue;
    }
    std::cout<<h;
    for(int k=0; k<q.cols(); ++k) std::cout<<' '<<q.col(k).transpose();
    std::cout<<'\n';
  }
  return std::cin.eof() ? 0 : 2;
}
