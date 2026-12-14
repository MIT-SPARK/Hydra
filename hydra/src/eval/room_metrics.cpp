/* -----------------------------------------------------------------------------
 * Copyright 2022 Massachusetts Institute of Technology.
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the documentation
 *     and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Research was sponsored by the United States Air Force Research Laboratory and
 * the United States Air Force Artificial Intelligence Accelerator and was
 * accomplished under Cooperative Agreement Number FA8750-19-2-1000. The views
 * and conclusions contained in this document are those of the authors and should
 * not be interpreted as representing the official policies, either expressed or
 * implied, of the United States Air Force or the U.S. Government. The U.S.
 * Government is authorized to reproduce and distribute reprints for Government
 * purposes notwithstanding any copyright notation herein.
 * -------------------------------------------------------------------------- */
#include "hydra/eval/room_metrics.h"

#include <numeric>
#include <sstream>
#include <stdexcept>

namespace hydra::eval {
namespace {

Eigen::MatrixXd computeOverlap(const RoomIndices& gt_rooms,
                               const RoomIndices& est_rooms) {
  Eigen::MatrixXd overlaps = Eigen::MatrixXd::Zero(gt_rooms.size(), est_rooms.size());

  size_t gt_idx = 0;
  for (const auto& gt_room_pair : gt_rooms) {
    size_t est_idx = 0;
    for (const auto& est_room_pair : est_rooms) {
      for (const auto& index : est_room_pair.second) {
        if (gt_room_pair.second.count(index)) {
          overlaps(gt_idx, est_idx) += 1.0;
        }
      }

      ++est_idx;
    }

    ++gt_idx;
  }

  return overlaps;
}

std::vector<size_t> getSizes(const RoomIndices& rooms) {
  std::vector<size_t> sizes;
  for (const auto& id_room_pair : rooms) {
    sizes.push_back(id_room_pair.second.size());
  }

  return sizes;
}

template <typename T>
std::string showVector(const std::vector<T>& vec) {
  std::stringstream ss;
  ss << "[";
  auto iter = vec.begin();
  while (iter != vec.end()) {
    ss << *iter;
    ++iter;
    if (iter != vec.end()) {
      ss << ", ";
    }
  }

  ss << "]";
  return ss.str();
}

std::string showMatrix(const Eigen::MatrixXd& mat) {
  std::stringstream ss;
  ss << "[";
  for (Eigen::Index r = 0; r < mat.rows(); ++r) {
    ss << "[";
    for (Eigen::Index c = 0; c < mat.cols(); ++c) {
      ss << mat(r, c);
      if (c < mat.cols() - 1) {
        ss << ", ";
      }
    }

    ss << "]";
    if (r < mat.rows() - 1) {
      ss << ", ";
    }
  }

  ss << "]";
  return ss.str();
}

}  // namespace

bool RoomMetrics::valid() const { return !gt_sizes.empty() || !est_sizes.empty(); }

RoomMetrics scoreRoomOverlaps(const std::vector<size_t>& gt_sizes,
                              const std::vector<size_t>& est_sizes,
                              const Eigen::MatrixXd& recall_overlaps,
                              const Eigen::MatrixXd& precision_overlaps) {
  for (const auto matrix : {&recall_overlaps, &precision_overlaps}) {
    if (matrix->rows() != static_cast<Eigen::Index>(gt_sizes.size()) ||
        matrix->cols() != static_cast<Eigen::Index>(est_sizes.size())) {
      throw std::invalid_argument("Room overlap dimensions do not match room sizes");
    }

    if (!matrix->allFinite() ||
        (matrix->size() && (matrix->minCoeff() < 0.0 || matrix->maxCoeff() > 1.0))) {
      throw std::invalid_argument(
          "Room overlap fractions must be finite and in [0, 1]");
    }
  }

  RoomMetrics result;
  result.gt_sizes = gt_sizes;
  result.est_sizes = est_sizes;
  result.recalls.resize(gt_sizes.size(), 0.0);
  result.precisions.resize(est_sizes.size(), 0.0);
  if (gt_sizes.empty() || est_sizes.empty()) {
    return result;
  }

  double recalled = 0.0;
  for (size_t i = 0; i < gt_sizes.size(); ++i) {
    result.recalls[i] = recall_overlaps.row(i).maxCoeff();
    recalled += result.recalls[i] * gt_sizes[i];
  }

  double precise = 0.0;
  for (size_t i = 0; i < est_sizes.size(); ++i) {
    result.precisions[i] = precision_overlaps.col(i).maxCoeff();
    precise += result.precisions[i] * est_sizes[i];
  }

  const auto gt_total = std::accumulate(gt_sizes.begin(), gt_sizes.end(), size_t{0});
  const auto est_total = std::accumulate(est_sizes.begin(), est_sizes.end(), size_t{0});
  result.total_recall = gt_total ? recalled / gt_total : 0.0;
  result.total_precision = est_total ? precise / est_total : 0.0;
  return result;
}

RoomMetrics scoreRooms(const RoomIndices& gt_rooms, const RoomIndices& est_rooms) {
  const auto gt_sizes = getSizes(gt_rooms);
  const auto est_sizes = getSizes(est_rooms);
  const auto overlaps = computeOverlap(gt_rooms, est_rooms);
  auto recall = overlaps;
  for (size_t i = 0; i < gt_sizes.size(); ++i) {
    recall.row(i) /= gt_sizes[i] ? gt_sizes[i] : 1;
  }

  auto precision = overlaps;
  for (size_t i = 0; i < est_sizes.size(); ++i) {
    precision.col(i) /= est_sizes[i] ? est_sizes[i] : 1;
  }

  auto result = scoreRoomOverlaps(gt_sizes, est_sizes, recall, precision);
  result.overlaps = overlaps;
  return result;
}

std::ostream& operator<<(std::ostream& out, const RoomMetrics& results) {
  out << "{";
  out << "\n  \"total_precision\": " << results.total_precision;
  out << ",\n  \"total_recall\": " << results.total_recall;
  out << ",\n  \"precisions\": " << showVector(results.precisions);
  out << ",\n  \"recalls\": " << showVector(results.recalls);
  out << ",\n  \"gt_sizes\": " << showVector(results.gt_sizes);
  out << ",\n  \"est_sizes\": " << showVector(results.est_sizes);
  out << ",\n  \"overlaps\": " << showMatrix(results.overlaps);
  out << "\n}";
  return out;
}

}  // namespace hydra::eval
