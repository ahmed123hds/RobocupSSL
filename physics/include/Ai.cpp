#include <algorithm>
#include <iostream>
#include <vector>

using namespace std;

int main() {
  auto findSquareRoot = [&](int x) {
    double left = 1.0;
    double right = 8.0;
    double precision = 1e-6;
    while (right - left > precision) {
      double mid = left + (right - left) / 2.0;
      if (mid <= (x / mid)) {
        left = mid + precision;
      } else {
        right = mid - precision;
      }
    }
    return right;
  };
  int sq;
  cin >> sq;
  cout << "Square Root of: " << sq << " is: " << findSquareRoot(sq) << endl;

  return 0;
}
