#include <stdio.h>
#include <assert.h>
#include "line_follow_math.h"
int main(void){
  int l, r;
  // centred line: both wheels equal, straight ahead
  assert(line_follow_p(3500, &l, &r) == 0);  assert(l == LINE_BASE_SPEED && r == LINE_BASE_SPEED);
  // line on the RIGHT (high position): left wheel faster -> turn right
  assert(line_follow_p(5000, &l, &r) == 0);  assert(l > r);
  // line on the LEFT (low position): right wheel faster -> turn left
  assert(line_follow_p(2000, &l, &r) == 0);  assert(r > l);
  // symmetric: same distance left and right gives mirrored speeds
  int l1, r1, l2, r2;
  line_follow_p(3500 + 1500, &l1, &r1);  line_follow_p(3500 - 1500, &l2, &r2);
  assert(l1 == r2 && r1 == l2);
  // further off-centre = harder correction
  int la, ra, lb, rb;
  line_follow_p(4000, &la, &ra);  line_follow_p(6000, &lb, &rb);
  assert((lb - rb) > (la - ra));
  // extreme edges never leave the -100..100 range
  line_follow_p(0, &l, &r);     assert(l >= -100 && l <= 100 && r >= -100 && r <= 100);
  line_follow_p(7000, &l, &r);  assert(l >= -100 && l <= 100 && r >= -100 && r <= 100);
  // no line: report failure, speeds untouched
  l = 123; r = 456;
  assert(line_follow_p(-1, &l, &r) == -1);  assert(l == 123 && r == 456);
  printf("all line follow checks passed\n");
  // print a small table so we can SEE what it does
  printf("position -> left,right\n");
  for (int p = 0; p <= 7000; p += 1000) { line_follow_p(p, &l, &r); printf("%5d -> %4d,%4d\n", p, l, r); }
}
