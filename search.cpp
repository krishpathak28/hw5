/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>

Search::Search(Mothership &mothership)
  : mothership(mothership),
    robotCount(mothership.getRobotCount())
{
}

void Search::preprocessAbysses()
{
  maxSafeSegment.assign(robotCount, TETHER_LENGTH);
  for (const Location &abyss : mothership.getAbysses()) {
    if (abyss.robot >= 0 && abyss.robot < robotCount) {
      maxSafeSegment[abyss.robot] =
        std::min(maxSafeSegment[abyss.robot], abyss.segment - 1);
    }
  }
}

int Search::countDebrisInRange(int robot, int lowSeg, int highSeg) const
{
  const std::vector<int> &debris = debrisByRobot[robot];
  if (debris.empty()){
    return 0;
  }
  auto lo = std::lower_bound(debris.begin(), debris.end(), lowSeg);
  auto hi = std::upper_bound(lo, debris.end(), highSeg);
  return static_cast<int>(hi - lo);
}

int Search::computeSignalStrength(int robot, int segment) const
{
  const int lowSeg = segment - SIGNAL_RADIUS;
  const int highSeg = segment + SIGNAL_RADIUS;

  int total = countDebrisInRange(robot, lowSeg, highSeg);

  if (robotCount >= 2) {
    const int left = (robot - 1 + robotCount) % robotCount;
    total += countDebrisInRange(left, lowSeg, highSeg);
  }

  if (robotCount >= 3) {
    const int right = (robot + 1) % robotCount;
    total += countDebrisInRange(right, lowSeg, highSeg);
  }

  return total;
}

void Search::pushRobot(int robot)
{
  const int pos = mothership.getRobotPosition(robot);
  if (pos >= maxSafeSegment[robot]) {
    return;
  }

  const int signal = computeSignalStrength(robot, pos);
  const int ver = ++robotVersion[robot];
  frontier.push(RobotCandidate{signal, pos, robot, ver});
}

void Search::notifyNeighbors(int robot)
{
  if (robotCount >= 2) {
    pushRobot((robot - 1 + robotCount) % robotCount);
  }

  if (robotCount >= 3) {
    pushRobot((robot + 1) % robotCount);
  }
}

SearchResult Search::findShipwreck()
{
  if (robotCount <= 0) {
    return SearchResult{false, Location{}};
  }

  preprocessAbysses();
  debrisByRobot.assign(robotCount, {});
  robotVersion.assign(robotCount, 0);
  while (!frontier.empty()) {
    frontier.pop();
  }

  for (int r = 0; r < robotCount; ++r) {
    pushRobot(r);
  }

  int activeRobot = -1;

  while (!frontier.empty()) {
    RobotCandidate top = frontier.top();
    frontier.pop();

    // Discard stale heap entries
    if (top.version != robotVersion[top.robot]) {
      continue;
    }

    const int robot = top.robot;
    int pos = mothership.getRobotPosition(robot);
    if (pos >= maxSafeSegment[robot]) {
      continue;
    }

    // Only pay the 200-tick switch cost when changing robots
    if (activeRobot != robot) {
      mothership.switchToRobot(robot);
      activeRobot = robot;
    }

    // Drive a batch of segments to amortize the 200-tick switch overhead
    int batchTarget = std::min(maxSafeSegment[robot], pos + BASE_BATCH_SEGMENTS);

    while (pos < batchTarget) {
      const int step = std::min(MAX_SEGMENTS_PER_DRIVE, batchTarget - pos);
      DriveResult result = mothership.driveActiveRobot(step);
      pos = mothership.getRobotPosition(robot);

      if (result.reason == DriveStopReason::ShipwreckFound) {
        return SearchResult{true, Location{robot, pos}};
      }

      if (result.reason == DriveStopReason::DebrisFound) {
        debrisByRobot[robot].push_back(pos);
        notifyNeighbors(robot);

        // Extend the current batch to exploit the debris cluster
        batchTarget = std::min(maxSafeSegment[robot], pos + DEBRIS_BONUS_SEGMENTS);
      }
    }

    // Re-insert robot with its updated position and signal strength
    pushRobot(robot);
  }

  return SearchResult{false, Location{}};
}