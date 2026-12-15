// Copyright (C) 2026 Miguel Ángel González Santamarta
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include "yolo_ros/3d/object_isolation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <numeric>
#include <unordered_map>
#include <utility>
#include <vector>

namespace yolo_ros::depth {

namespace {

/// @brief Weighted median of `values`, using the first sorted index whose
/// cumulative weight reaches half of the total weight.
double weighted_median(const std::vector<double> &values,
                       const std::vector<double> &weights) {
  if (values.empty()) {
    return 0.0;
  }

  std::vector<std::size_t> order(values.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(),
            [&values](std::size_t a, std::size_t b) {
              return values[a] < values[b];
            });

  double total = 0.0;
  for (const std::size_t i : order) {
    total += weights[i];
  }

  const double half = 0.5 * total;
  double cumulative = 0.0;
  for (const std::size_t i : order) {
    cumulative += weights[i];
    if (cumulative >= half) {
      return values[i];
    }
  }

  return values[order.back()];
}

/// @brief Unit weights with isolation disabled, used for every fallback path.
IsolationResult baseline(std::size_t count) {
  return IsolationResult{std::vector<double>(count, 1.0), false, 0.0};
}

/// @brief Union-find root lookup with path compression.
std::size_t find_root(std::vector<std::size_t> &parent, std::size_t i) {
  while (parent[i] != i) {
    parent[i] = parent[parent[i]];
    i = parent[i];
  }
  return i;
}

/// @brief Merge the sets containing `a` and `b`.
void unite_sets(std::vector<std::size_t> &parent, std::size_t a,
                std::size_t b) {
  a = find_root(parent, a);
  b = find_root(parent, b);
  if (a != b) {
    parent[b] = a;
  }
}

/// @brief Upper bound on clustered candidates, keeping the methods bounded.
constexpr std::size_t kMaxCandidates = 20000;

/// @brief Pack a 3D integer cell coordinate into a single hash key.
long long pack_cell(long long cx, long long cy, long long cz) {
  constexpr long long mask = (1LL << 21) - 1;
  return ((cx & mask) << 42) | ((cy & mask) << 21) | (cz & mask);
}

/// @brief Integer cell coordinate of `value` for cells of size `cell`.
long long cell_coordinate(double value, double cell) {
  return static_cast<long long>(std::floor(value / cell));
}

/// @brief In-band point indices, deterministically subsampled to the cap.
std::vector<std::size_t>
collect_candidates(const std::vector<IsolationPoint> &points, double z0,
                   double band) {
  std::vector<std::size_t> candidates;
  candidates.reserve(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (std::abs(points[i][2] - z0) <= band) {
      candidates.push_back(i);
    }
  }

  if (candidates.size() > kMaxCandidates) {
    const std::size_t step =
        (candidates.size() + kMaxCandidates - 1) / kMaxCandidates;
    std::vector<std::size_t> subsampled;
    subsampled.reserve((candidates.size() + step - 1) / step);
    for (std::size_t i = 0; i < candidates.size(); i += step) {
      subsampled.push_back(candidates[i]);
    }
    candidates.swap(subsampled);
  }

  return candidates;
}

/// @brief Centroid of the seed points, or of every point when none is valid.
std::array<double, 3>
seed_centroid(const std::vector<IsolationPoint> &points,
              const std::vector<std::size_t> &seed_indices) {
  std::array<double, 3> centroid{0.0, 0.0, 0.0};
  std::size_t n = 0;
  for (const std::size_t idx : seed_indices) {
    if (idx < points.size()) {
      centroid[0] += points[idx][0];
      centroid[1] += points[idx][1];
      centroid[2] += points[idx][2];
      ++n;
    }
  }

  if (n == 0) {
    for (const IsolationPoint &point : points) {
      centroid[0] += point[0];
      centroid[1] += point[1];
      centroid[2] += point[2];
      ++n;
    }
  }

  if (n > 0) {
    const double d = static_cast<double>(n);
    centroid[0] /= d;
    centroid[1] /= d;
    centroid[2] /= d;
  }

  return centroid;
}

/// @brief Global point index -> local candidate index lookup.
std::unordered_map<std::size_t, std::size_t>
local_indices(const std::vector<std::size_t> &candidates) {
  std::unordered_map<std::size_t, std::size_t> lookup;
  lookup.reserve(candidates.size() * 2);
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    lookup.emplace(candidates[i], i);
  }
  return lookup;
}

} // namespace

IsolationResult compute_isolation_weights(
    const std::vector<IsolationPoint> &points, const std::vector<int> &xs,
    const std::vector<int> &ys, int box_center_x, int box_center_y,
    int box_size_x, int box_size_y, double theta,
    const std::vector<std::size_t> &seed_indices,
    const std::vector<double> &spatial_weights, int stride,
    const IsolationParams &params) {
  if (!params.enable || points.size() < static_cast<std::size_t>(
                                            std::max(params.min_points, 0))) {
    return baseline(points.size());
  }

  if (points.empty()) {
    return baseline(0);
  }

  // Object depth: weighted median over the seed points, or over every point
  // when no seeds were supplied.
  std::vector<double> seed_z;
  std::vector<double> seed_w;
  if (seed_indices.empty()) {
    seed_z.reserve(points.size());
    seed_w.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
      seed_z.push_back(points[i][2]);
      seed_w.push_back(i < spatial_weights.size() ? spatial_weights[i] : 1.0);
    }
  } else {
    seed_z.reserve(seed_indices.size());
    seed_w.reserve(seed_indices.size());
    for (const std::size_t idx : seed_indices) {
      if (idx < points.size()) {
        seed_z.push_back(points[idx][2]);
        seed_w.push_back(idx < spatial_weights.size() ? spatial_weights[idx]
                                                      : 1.0);
      }
    }
  }
  const double z0 = weighted_median(seed_z, seed_w);

  // Depth band grows with range to keep the isolation scale-invariant.
  const double band = std::min(std::max(params.depth_band, 0.20 * z0), 1.0);
  // Neighbour tolerance grows with range to keep clustering scale-invariant.
  const double tol = std::min(std::max(params.tolerance, 0.03 * z0), 0.15);

  // Per-point isolation weight: 1 for the selected component, 0 elsewhere.
  std::vector<double> iw(points.size(), 0.0);

  if (params.method == "euclidean") {
    // Candidate set: points inside the adaptive depth band.
    std::vector<bool> is_candidate(points.size(), false);
    std::vector<std::size_t> candidates;
    for (std::size_t i = 0; i < points.size(); ++i) {
      if (std::abs(points[i][2] - z0) <= band) {
        is_candidate[i] = true;
        candidates.push_back(i);
      }
    }

    // Map every candidate pixel to its point index so stride-spaced
    // neighbours can be looked up directly.
    std::map<std::pair<int, int>, std::size_t> pixel_index;
    for (const std::size_t i : candidates) {
      pixel_index[{xs[i], ys[i]}] = i;
    }

    // Union-find over candidates, connecting pixels one stride apart.
    std::vector<std::size_t> parent(points.size());
    for (const std::size_t i : candidates) {
      parent[i] = i;
    }
    const int step = std::max(stride, 1);
    const std::pair<int, int> offsets[8] = {
        {-step, -step}, {-step, 0},    {-step, step}, {0, -step},
        {0, step},      {step, -step}, {step, 0},     {step, step}};
    for (const std::size_t i : candidates) {
      for (const auto &offset : offsets) {
        const auto it =
            pixel_index.find({xs[i] + offset.first, ys[i] + offset.second});
        if (it != pixel_index.end()) {
          unite_sets(parent, i, it->second);
        }
      }
    }

    // Smallest point index per component and seed counts per component.
    std::map<std::size_t, std::size_t> min_index;
    std::map<std::size_t, int> seed_count;
    for (const std::size_t i : candidates) {
      const std::size_t root = find_root(parent, i);
      const auto min_it = min_index.find(root);
      if (min_it == min_index.end() || i < min_it->second) {
        min_index[root] = i;
      }
    }
    for (const std::size_t idx : seed_indices) {
      if (idx < points.size() && is_candidate[idx]) {
        ++seed_count[find_root(parent, idx)];
      }
    }

    // Select the component with the most seeds; break ties by smallest index.
    std::size_t selected_root = points.size();
    int best_seeds = 0;
    for (const auto &entry : seed_count) {
      const std::size_t root = entry.first;
      if (entry.second > best_seeds ||
          (entry.second == best_seeds &&
           (selected_root == points.size() ||
            min_index[root] < min_index[selected_root]))) {
        best_seeds = entry.second;
        selected_root = root;
      }
    }

    // No seed landed in any component: pick the component whose 3D centroid
    // is closest to the seed centroid.
    if (selected_root == points.size() && !min_index.empty()) {
      double seed_cx = 0.0;
      double seed_cy = 0.0;
      double seed_cz = 0.0;
      std::size_t seed_n = 0;
      for (const std::size_t idx : seed_indices) {
        if (idx < points.size()) {
          seed_cx += points[idx][0];
          seed_cy += points[idx][1];
          seed_cz += points[idx][2];
          ++seed_n;
        }
      }
      if (seed_n == 0) {
        for (const IsolationPoint &point : points) {
          seed_cx += point[0];
          seed_cy += point[1];
          seed_cz += point[2];
        }
        seed_n = points.size();
      }
      if (seed_n > 0) {
        const double n = static_cast<double>(seed_n);
        seed_cx /= n;
        seed_cy /= n;
        seed_cz /= n;
      }

      std::map<std::size_t, std::array<double, 3>> centroid_sum;
      std::map<std::size_t, std::size_t> centroid_count;
      for (const std::size_t i : candidates) {
        const std::size_t root = find_root(parent, i);
        auto &sum = centroid_sum[root];
        sum[0] += points[i][0];
        sum[1] += points[i][1];
        sum[2] += points[i][2];
        ++centroid_count[root];
      }

      double best_dist = 0.0;
      for (const auto &entry : centroid_sum) {
        const std::size_t root = entry.first;
        const double n = static_cast<double>(centroid_count[root]);
        const double dx = entry.second[0] / n - seed_cx;
        const double dy = entry.second[1] / n - seed_cy;
        const double dz = entry.second[2] / n - seed_cz;
        const double dist = dx * dx + dy * dy + dz * dz;
        if (selected_root == points.size() || dist < best_dist ||
            (dist == best_dist && min_index[root] < min_index[selected_root])) {
          best_dist = dist;
          selected_root = root;
        }
      }
    }

    if (selected_root != points.size()) {
      for (const std::size_t i : candidates) {
        if (find_root(parent, i) == selected_root) {
          iw[i] = 1.0;
        }
      }
    }
  } else if (params.method == "dbscan") {
    // Candidate set inside the adaptive depth band, deterministically capped.
    const double eps = std::max(tol, 1e-6);
    const std::vector<std::size_t> candidates =
        collect_candidates(points, z0, band);
    const std::size_t candidate_count = candidates.size();
    const std::size_t min_samples =
        static_cast<std::size_t>(std::max(params.dbscan_min_samples, 1));

    // Hash grid keyed by the eps-sized cell of every candidate.
    std::unordered_map<long long, std::vector<std::size_t>> grid;
    grid.reserve(candidate_count * 2);
    std::vector<std::array<long long, 3>> cell_of(candidate_count);
    for (std::size_t i = 0; i < candidate_count; ++i) {
      const IsolationPoint &point = points[candidates[i]];
      cell_of[i] = {cell_coordinate(point[0], eps),
                    cell_coordinate(point[1], eps),
                    cell_coordinate(point[2], eps)};
      grid[pack_cell(cell_of[i][0], cell_of[i][1], cell_of[i][2])].push_back(i);
    }

    // Gather the candidates within eps from the 27 cells around `i`.
    const double eps_sq = eps * eps;
    const auto region_query = [&](std::size_t i) {
      std::vector<std::size_t> neighbours;
      const IsolationPoint &pi = points[candidates[i]];
      for (long long dx = -1; dx <= 1; ++dx) {
        for (long long dy = -1; dy <= 1; ++dy) {
          for (long long dz = -1; dz <= 1; ++dz) {
            const auto it = grid.find(pack_cell(
                cell_of[i][0] + dx, cell_of[i][1] + dy, cell_of[i][2] + dz));
            if (it == grid.end()) {
              continue;
            }
            for (const std::size_t w : it->second) {
              const IsolationPoint &pw = points[candidates[w]];
              const double ddx = pi[0] - pw[0];
              const double ddy = pi[1] - pw[1];
              const double ddz = pi[2] - pw[2];
              if (ddx * ddx + ddy * ddy + ddz * ddz <= eps_sq) {
                neighbours.push_back(w);
              }
            }
          }
        }
      }
      return neighbours;
    };

    constexpr int unvisited = -2;
    constexpr int noise = -1;
    std::vector<int> label(candidate_count, unvisited);
    std::vector<bool> queued(candidate_count, false);
    int cluster_count = 0;
    for (std::size_t i = 0; i < candidate_count; ++i) {
      if (label[i] != unvisited) {
        continue;
      }
      std::vector<std::size_t> neighbours = region_query(i);
      if (neighbours.size() < min_samples) {
        label[i] = noise;
        continue;
      }

      const int cluster = cluster_count++;
      label[i] = cluster;
      std::vector<std::size_t> queue;
      queue.reserve(neighbours.size());
      for (const std::size_t q : neighbours) {
        if (q != i && !queued[q]) {
          queued[q] = true;
          queue.push_back(q);
        }
      }
      for (std::size_t head = 0; head < queue.size(); ++head) {
        const std::size_t q = queue[head];
        if (label[q] == noise) {
          label[q] = cluster;
        }
        if (label[q] != unvisited) {
          continue;
        }
        label[q] = cluster;
        const std::vector<std::size_t> q_neighbours = region_query(q);
        if (q_neighbours.size() >= min_samples) {
          for (const std::size_t w : q_neighbours) {
            if (!queued[w] && (label[w] == unvisited || label[w] == noise)) {
              queued[w] = true;
              queue.push_back(w);
            }
          }
        }
      }
    }

    // Seed counts and smallest point index per cluster.
    const auto lookup = local_indices(candidates);
    std::vector<int> seed_count(static_cast<std::size_t>(cluster_count), 0);
    std::vector<std::size_t> min_index(static_cast<std::size_t>(cluster_count),
                                       points.size());
    for (std::size_t i = 0; i < candidate_count; ++i) {
      if (label[i] >= 0) {
        const std::size_t c = static_cast<std::size_t>(label[i]);
        min_index[c] = std::min(min_index[c], candidates[i]);
      }
    }
    for (const std::size_t idx : seed_indices) {
      const auto it = lookup.find(idx);
      if (it != lookup.end() && label[it->second] >= 0) {
        ++seed_count[static_cast<std::size_t>(label[it->second])];
      }
    }

    // Select the cluster with the most seeds; break ties by smallest index.
    int selected = -1;
    int best_seeds = 0;
    for (int c = 0; c < cluster_count; ++c) {
      const std::size_t uc = static_cast<std::size_t>(c);
      if (seed_count[uc] > best_seeds ||
          (seed_count[uc] == best_seeds && best_seeds > 0 &&
           (selected < 0 ||
            min_index[uc] < min_index[static_cast<std::size_t>(selected)]))) {
        best_seeds = seed_count[uc];
        selected = c;
      }
    }

    // No seed clustered: pick the cluster closest to the seed centroid.
    if (selected < 0 && cluster_count > 0) {
      const std::array<double, 3> seed_c = seed_centroid(points, seed_indices);
      std::vector<std::array<double, 3>> sum(
          static_cast<std::size_t>(cluster_count), {0.0, 0.0, 0.0});
      std::vector<std::size_t> members(static_cast<std::size_t>(cluster_count),
                                       0);
      for (std::size_t i = 0; i < candidate_count; ++i) {
        if (label[i] >= 0) {
          const std::size_t c = static_cast<std::size_t>(label[i]);
          const IsolationPoint &point = points[candidates[i]];
          sum[c][0] += point[0];
          sum[c][1] += point[1];
          sum[c][2] += point[2];
          ++members[c];
        }
      }

      double best_dist = 0.0;
      for (int c = 0; c < cluster_count; ++c) {
        const std::size_t uc = static_cast<std::size_t>(c);
        if (members[uc] == 0) {
          continue;
        }
        const double n = static_cast<double>(members[uc]);
        const double dx = sum[uc][0] / n - seed_c[0];
        const double dy = sum[uc][1] / n - seed_c[1];
        const double dz = sum[uc][2] / n - seed_c[2];
        const double dist = dx * dx + dy * dy + dz * dz;
        if (selected < 0 || dist < best_dist ||
            (dist == best_dist &&
             min_index[uc] < min_index[static_cast<std::size_t>(selected)])) {
          best_dist = dist;
          selected = c;
        }
      }
    }

    if (selected >= 0) {
      for (std::size_t i = 0; i < candidate_count; ++i) {
        if (label[i] == selected) {
          iw[candidates[i]] = 1.0;
        }
      }
    }
  } else if (params.method == "voxel") {
    const double voxel = std::max(params.voxel_size, 1e-6);
    const double eps = std::max(tol, 1.5 * voxel);
    const std::vector<std::size_t> candidates =
        collect_candidates(points, z0, band);
    const std::size_t candidate_count = candidates.size();

    // Group candidates by voxel and accumulate each voxel centroid.
    std::unordered_map<long long, std::size_t> voxel_lookup;
    voxel_lookup.reserve(candidate_count * 2);
    std::vector<std::array<double, 3>> centroid_sum;
    std::vector<std::size_t> centroid_count;
    std::vector<std::size_t> point_voxel(candidate_count);
    for (std::size_t i = 0; i < candidate_count; ++i) {
      const IsolationPoint &point = points[candidates[i]];
      const long long key = pack_cell(cell_coordinate(point[0], voxel),
                                      cell_coordinate(point[1], voxel),
                                      cell_coordinate(point[2], voxel));
      const auto it = voxel_lookup.find(key);
      std::size_t v = 0;
      if (it == voxel_lookup.end()) {
        v = centroid_sum.size();
        voxel_lookup.emplace(key, v);
        centroid_sum.push_back({0.0, 0.0, 0.0});
        centroid_count.push_back(0);
      } else {
        v = it->second;
      }
      point_voxel[i] = v;
      centroid_sum[v][0] += point[0];
      centroid_sum[v][1] += point[1];
      centroid_sum[v][2] += point[2];
      ++centroid_count[v];
    }

    const std::size_t voxel_count = centroid_sum.size();
    std::vector<std::array<double, 3>> centroids(voxel_count);
    for (std::size_t v = 0; v < voxel_count; ++v) {
      const double n = static_cast<double>(centroid_count[v]);
      centroids[v] = {centroid_sum[v][0] / n, centroid_sum[v][1] / n,
                      centroid_sum[v][2] / n};
    }

    // Euclidean connected components over voxel centroids with radius eps.
    std::vector<std::size_t> parent(voxel_count);
    std::iota(parent.begin(), parent.end(), 0);
    std::unordered_map<long long, std::vector<std::size_t>> grid;
    grid.reserve(voxel_count * 2);
    std::vector<std::array<long long, 3>> cell_of(voxel_count);
    for (std::size_t v = 0; v < voxel_count; ++v) {
      cell_of[v] = {cell_coordinate(centroids[v][0], eps),
                    cell_coordinate(centroids[v][1], eps),
                    cell_coordinate(centroids[v][2], eps)};
      grid[pack_cell(cell_of[v][0], cell_of[v][1], cell_of[v][2])].push_back(v);
    }

    const double eps_sq = eps * eps;
    for (std::size_t v = 0; v < voxel_count; ++v) {
      for (long long dx = -1; dx <= 1; ++dx) {
        for (long long dy = -1; dy <= 1; ++dy) {
          for (long long dz = -1; dz <= 1; ++dz) {
            const auto it = grid.find(pack_cell(
                cell_of[v][0] + dx, cell_of[v][1] + dy, cell_of[v][2] + dz));
            if (it == grid.end()) {
              continue;
            }
            for (const std::size_t w : it->second) {
              if (w == v) {
                continue;
              }
              const double ddx = centroids[v][0] - centroids[w][0];
              const double ddy = centroids[v][1] - centroids[w][1];
              const double ddz = centroids[v][2] - centroids[w][2];
              if (ddx * ddx + ddy * ddy + ddz * ddz <= eps_sq) {
                unite_sets(parent, v, w);
              }
            }
          }
        }
      }
    }

    // Seeded voxels and smallest point index per component.
    const auto lookup = local_indices(candidates);
    std::vector<bool> seeded(voxel_count, false);
    for (const std::size_t idx : seed_indices) {
      const auto it = lookup.find(idx);
      if (it != lookup.end()) {
        seeded[point_voxel[it->second]] = true;
      }
    }
    std::vector<int> seed_voxels(voxel_count, 0);
    std::vector<std::size_t> min_index(voxel_count, points.size());
    for (std::size_t i = 0; i < candidate_count; ++i) {
      const std::size_t root = find_root(parent, point_voxel[i]);
      min_index[root] = std::min(min_index[root], candidates[i]);
    }
    for (std::size_t v = 0; v < voxel_count; ++v) {
      if (seeded[v]) {
        ++seed_voxels[find_root(parent, v)];
      }
    }

    // Select the component with the most seed voxels; ties by smallest index.
    std::size_t selected = voxel_count;
    int best_seeds = 0;
    for (std::size_t v = 0; v < voxel_count; ++v) {
      if (find_root(parent, v) != v) {
        continue;
      }
      if (seed_voxels[v] > best_seeds ||
          (seed_voxels[v] == best_seeds && best_seeds > 0 &&
           (selected == voxel_count || min_index[v] < min_index[selected]))) {
        best_seeds = seed_voxels[v];
        selected = v;
      }
    }

    // No seeded component: pick the one closest to the seed centroid.
    if (selected == voxel_count && voxel_count > 0) {
      const std::array<double, 3> seed_c = seed_centroid(points, seed_indices);
      std::vector<std::array<double, 3>> sum(voxel_count, {0.0, 0.0, 0.0});
      std::vector<std::size_t> members(voxel_count, 0);
      for (std::size_t v = 0; v < voxel_count; ++v) {
        const std::size_t root = find_root(parent, v);
        const double n = static_cast<double>(centroid_count[v]);
        sum[root][0] += centroids[v][0] * n;
        sum[root][1] += centroids[v][1] * n;
        sum[root][2] += centroids[v][2] * n;
        members[root] += centroid_count[v];
      }

      double best_dist = 0.0;
      for (std::size_t v = 0; v < voxel_count; ++v) {
        if (find_root(parent, v) != v || members[v] == 0) {
          continue;
        }
        const double n = static_cast<double>(members[v]);
        const double dx = sum[v][0] / n - seed_c[0];
        const double dy = sum[v][1] / n - seed_c[1];
        const double dz = sum[v][2] / n - seed_c[2];
        const double dist = dx * dx + dy * dy + dz * dz;
        if (selected == voxel_count || dist < best_dist ||
            (dist == best_dist && min_index[v] < min_index[selected])) {
          best_dist = dist;
          selected = v;
        }
      }
    }

    if (selected != voxel_count) {
      for (std::size_t i = 0; i < candidate_count; ++i) {
        if (find_root(parent, point_voxel[i]) == selected) {
          iw[candidates[i]] = 1.0;
        }
      }
    }
  } else {
    // Soft method and every unknown method: full weight inside the band,
    // linear ramp to the outer edge.
    for (std::size_t i = 0; i < points.size(); ++i) {
      iw[i] = std::clamp(
          (1.5 * band - std::abs(points[i][2] - z0)) / (0.5 * band), 0.0, 1.0);
    }
  }

  double total = 0.0;
  double retained = 0.0;
  std::size_t count = 0;
  double min_z = 0.0;
  double max_z = 0.0;
  bool have_depth = false;
  double centroid_x_num = 0.0;
  double centroid_y_num = 0.0;
  double centroid_den = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double sw = i < spatial_weights.size() ? spatial_weights[i] : 1.0;
    total += sw;
    retained += iw[i] * sw;
    if (iw[i] > 0.0) {
      ++count;
      const double z = points[i][2];
      if (!have_depth) {
        min_z = z;
        max_z = z;
        have_depth = true;
      } else {
        min_z = std::min(min_z, z);
        max_z = std::max(max_z, z);
      }
      centroid_x_num += iw[i] * sw * static_cast<double>(xs[i]);
      centroid_y_num += iw[i] * sw * static_cast<double>(ys[i]);
      centroid_den += iw[i] * sw;
    }
  }

  const double fraction = total > 0.0 ? retained / total : 0.0;
  const double depth_range = have_depth ? max_z - min_z : 0.0;

  bool inside = false;
  if (centroid_den > 0.0) {
    const double centroid_x = centroid_x_num / centroid_den;
    const double centroid_y = centroid_y_num / centroid_den;
    const double dx = centroid_x - static_cast<double>(box_center_x);
    const double dy = centroid_y - static_cast<double>(box_center_y);
    const double cos_t = std::cos(-theta);
    const double sin_t = std::sin(-theta);
    const double local_x = dx * cos_t - dy * sin_t;
    const double local_y = dx * sin_t + dy * cos_t;
    const double half_box =
        0.5 * static_cast<double>(std::max(box_size_x, box_size_y));
    inside = std::hypot(local_x, local_y) <= half_box;
  }

  const double confidence = std::max(params.confidence, 1e-6);
  const double min_points = static_cast<double>(std::max(params.min_points, 1));
  double gate =
      std::min(fraction / confidence, static_cast<double>(count) / min_points);
  if (depth_range > 2.0 * band) {
    gate = std::min(gate, (2.0 * band) / depth_range);
  }
  if (!inside) {
    gate = 0.0;
  }
  const double g = std::clamp(gate, 0.0, 1.0);

  std::vector<double> weights(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    weights[i] = g * iw[i] + (1.0 - g);
  }

  return IsolationResult{std::move(weights), g >= 1.0, fraction};
}

} // namespace yolo_ros::depth
