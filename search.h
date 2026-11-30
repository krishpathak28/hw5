/*
 * STUDENT CODE - EDIT THIS FILE
 * Keep the class name and required interface.
 * Otherwise, add or change any data members or
 * member functions.
 */

#pragma once

#include <queue>
#include <vector>

#include "mothership.h"
#include "seafloor_survey.h"

// #include "examples/robot_selector.h" // EXAMPLE

class Search
{
public:
  explicit Search(Mothership &mothership); // REQUIRED

  SearchResult findShipwreck(); // REQUIRED

private:
  // Heap entry for prioritizing robots (higher signal first, then shallower depth)
  struct RobotCandidate
  {
    int signal;
    int position;
    int robot;
    int version;

    // Max-heap comparator: higher signal wins; ties favor less-explored (smaller position)
    bool operator<(const RobotCandidate &other) const
    {
      if (signal != other.signal)
      {
        return signal < other.signal;
      }
      return position > other.position;
    }
  };

  Mothership &mothership; // REQUIRED

  // Tuning constants
  static constexpr int SIGNAL_RADIUS = 500;
  static constexpr int BASE_BATCH_SEGMENTS = 1000;   // Amortizes the 200-tick switch cost
  static constexpr int DEBRIS_BONUS_SEGMENTS = 500;  // Extend batch when hitting debris

  // Per-robot state (lean memory footprint for 100k+ robots)
  int robotCount = 0;
  std::vector<int> maxSafeSegment;
  std::vector<std::vector<int>> debrisByRobot;
  std::vector<int> robotVersion;
  std::priority_queue<RobotCandidate> frontier;

  // Helper methods
  void preprocessAbysses();
  int countDebrisInRange(int robot, int lowSeg, int highSeg) const;
  int computeSignalStrength(int robot, int segment) const;
  void pushRobot(int robot);
  void notifyNeighbors(int robot);
};
