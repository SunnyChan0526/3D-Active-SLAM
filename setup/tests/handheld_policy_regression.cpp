#include <exploration_manager/handheld_policy.h>
#include <cassert>
#include <limits>
#include <iostream>
int main() {
  using namespace ms_planner;
  assert(handheldClosureResult(handheldClosureTag(7,true),7)==1);
  assert(handheldClosureResult(handheldClosureTag(7,true),8)==0);
  assert(handheldClosureResult(handheldClosureTag(7,false),7)==-1);
  std::atomic<std::uint64_t> feedback{0};
  handheldStoreClosureFeedback(feedback,8,true);
  handheldStoreClosureFeedback(feedback,7,false);
  assert(handheldClosureResult(feedback.load(),8)==1);
  // Both thresholds are required (author's drone rule); no simulated time input.
  assert(!handheldGlobalRefresh(.14, 0, 10, true));
  assert(!handheldGlobalRefresh(.15, 0, 10, true));   // frontier churn alone: no refresh
  assert(!handheldGlobalRefresh(0, 1, 10, true));     // progress alone: no refresh
  assert(!handheldGlobalRefresh(.14, 1, 10, true));
  assert(handheldGlobalRefresh(.15, 1, 10, true));
  assert(!handheldGlobalRefresh(1, 1, 11, true));
  assert(handheldGlobalRefresh(0, 0, 0, false));
  assert(!handheldGlobalRefresh(0, 0, 0, true));
  for (int elapsed_seconds = 0; elapsed_seconds < 600; ++elapsed_seconds)
    assert(!handheldGlobalRefresh(0, 0, 10, true));
  // SLC candidates that appeared after the tour was planned trigger one refresh.
  assert(handheldGlobalRefresh(0, 0, 10, true, true));
  assert(!handheldGlobalRefresh(0, 0, 10, true, false));
  // Actual position AND actual heading are required for frontier observations.
  assert(handheldReached(.49, .19));
  assert(!handheldReached(.51, 0));
  assert(!handheldReached(.1, .21));
  assert(handheldReached(.1, .5, .52));
  assert(!handheldReached(.1, .53, .52));
  assert(!handheldReached(std::numeric_limits<double>::quiet_NaN(), 0));
  assert(!handheldReached(.1, std::numeric_limits<double>::quiet_NaN()));
  // After a reached goal, the next goal waits for the refreshed tour, up to the limit.
  HandheldTourHold hold;
  hold.goalReached();
  assert(!hold.begin(10));                             // default 0: off
  hold.limit = 3;
  assert(hold.begin(10) && hold.waiting());
  assert(!hold.expired(10) && !hold.expired(12.9));
  assert(hold.expired(13) && hold.expired(9));         // limit reached, or clock jumped back
  hold.clear();                                        // new tour arrived or limit reached
  assert(!hold.waiting() && !hold.begin(14));          // a shown goal is never held back
  hold.goalReached();
  assert(!hold.waiting() && hold.begin(20) && !hold.expired(22));
  std::cout << "Handheld feedback policy regression passed" << std::endl;
}
