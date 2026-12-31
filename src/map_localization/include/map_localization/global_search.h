#pragma once
// Finds the robot anywhere on the map without an initial guess.
//
//  1. every standing place x every heading is scored on a coarse distance grid
//  2. the best ones are improved on a finer grid
//  3. clearly different candidates are aligned with the map
//  4. the winner must be good AND clearly better than every other place
#include <string>

#include <map_localization/scan_match.h>

namespace map_localization {

struct SearchConfig {
  double sensor_height = 1.23;      // m, LiDAR above the ground
  double yaw_step = radians(5);
  int probes = 400;                 // points used by the coarse stages
  double probe_range = 40.0;        // m
  int keep = 3000;                  // poses that enter stage 2
  int refine = 30;                  // candidates that enter stage 3
  int threads = 8;
  // Acceptance
  double min_inlier_ratio = 0.60;
  double min_margin = 0.12;         // to the best pose elsewhere
  double max_rms = 0.12;            // m
  double max_penetration = 0.12;
  int min_structure = 150;          // points above the ground
  // Weakest direction, as a share of the points. 0.003 is about 5 cm there; a
  // perfect corridor reaches 0.001 to 0.002 through the noise of the normals.
  double min_information = 0.003;
  double apart = 1.0;               // m, poses farther apart are different places
  double apart_yaw = radians(8);
  // Heading of the LiDAR in the map when a sensor measures it, tolerance < 0: unknown.
  double heading = 0, heading_tolerance = -1;
};

struct Candidate {
  MatchResult match;
  double coarse = 0, penetration = 0, score = 0;
};

struct SearchResult {
  bool accepted = false;
  std::string reason;                 // why not
  std::vector<Candidate> candidates;  // best first, all different places
  double margin = 0;
  double seconds = 0;
  const MatchResult& best() const { return candidates.front().match; }
};

// scan: points in a gravity aligned frame with its origin at the LiDAR, free of
// motion distortion. The pose found is map <- that frame.
SearchResult search(const PriorMap& map, const Points& places, const Points& scan, const SearchConfig& config);

}  // namespace map_localization
