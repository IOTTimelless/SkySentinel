// Dump a bounded OcTree at native resolution. Bytes in Z,Y,X order:
// 0 = absent, 1 = known free, 2 = occupied.
#include <octomap/OcTree.h>
#include <cmath>
#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
  if (argc != 3) return 2;
  octomap::OcTree tree(0.1);
  if (!tree.readBinary(argv[1]) || tree.size() <= 1) return 3;
  double xmin,ymin,zmin,xmax,ymax,zmax;
  tree.getMetricMin(xmin,ymin,zmin);
  tree.getMetricMax(xmax,ymax,zmax);
  const double r = tree.getResolution();
  if (!(r >= 0.05 && r <= 0.5)) return 4;
  int lo[3], n[3];
  const double low[] = {xmin,ymin,zmin}, high[] = {xmax,ymax,zmax};
  long long volume = 1;
  for (int i=0; i<3; ++i) {
    if (!std::isfinite(low[i]) || !std::isfinite(high[i])) return 5;
    lo[i] = std::floor(low[i]/r + 1e-6);
    n[i] = std::ceil(high[i]/r - 1e-6) - lo[i];
    if (n[i]<=0 || n[i]>2000) return 5;
    volume *= n[i];
  }
  if (volume > 50000000) return 5;
  std::ofstream out(argv[2], std::ios::binary);
  if (!out) return 6;
  for (int z=0; z<n[2]; ++z)
    for (int y=0; y<n[1]; ++y)
      for (int x=0; x<n[0]; ++x) {
        auto* node = tree.search((lo[0]+x+0.5)*r,(lo[1]+y+0.5)*r,(lo[2]+z+0.5)*r);
        out.put(node ? (tree.isNodeOccupied(node) ? 2 : 1) : 0);
      }
  out.close();
  if (!out) return 6;
  std::cout << lo[0] << " " << lo[1] << " " << lo[2] << " "
            << n[0] << " " << n[1] << " " << n[2] << " " << r << "\n";
}
