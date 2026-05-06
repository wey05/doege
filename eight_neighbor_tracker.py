#!/usr/bin/env python3
"""
EightNeighborTracker - 基于Moore邻域边界追踪算法的赛道线追踪器

核心功能:
  1. HSV颜色提取 -> 二值化预处理
  2. 八邻域双向边界追踪(左/右边缘)
  3. 中线重建与平滑
  4. 虚线/实线自动分类
  5. 航向误差+曲率计算 -> 转向控制输出
"""

import cv2
import numpy as np
import math


DIRECTIONS = [
    (-1, 0), (-1, 1), (0, 1), (1, 1),
    (1, 0), (1, -1), (0, -1), (-1, -1)
]


class EightNeighborTracker:
    def __init__(self, image_width=640, image_height=480,
                 color_lower=np.array([20, 80, 80]),
                 color_upper=np.array([35, 255, 255])):
        self.img_w = image_width
        self.img_h = image_height
        self.color_lower = color_lower
        self.color_upper = color_upper

        self.Kp_lateral = 0.0025
        self.Kp_heading = 1.8
        self.Kd_heading = 0.35
        self.Kp_curve = 0.08
        self.Ki_integral = 0.0008

        self.last_heading_error = 0.0
        self.integral_error = 0.0
        self.last_steer = 0.0
        self.steer_alpha = 0.55

        self.max_integral = 0.15

    def _preprocess(self, bgr_image):
        img = cv2.resize(bgr_image, (self.img_w, self.img_h))
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.color_lower, self.color_upper)

        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        return mask, img

    def _find_seeds(self, binary, search_row, center_col, half_range=120):
        h, w = binary.shape
        ys, xs = np.where(binary > 0)

        if len(ys) == 0:
            return None, None

        centroid_y = int(np.mean(ys))
        centroid_x = int(np.mean(xs))

        bottom_region_start = int(h * 0.5)
        bottom_mask = ys >= bottom_region_start
        if np.any(bottom_mask):
            bottom_ys = ys[bottom_mask]
            bottom_xs = xs[bottom_mask]
            bottom_center_y = int(np.mean(bottom_ys))
            bottom_center_x = int(np.mean(bottom_xs))
        else:
            bottom_center_y = centroid_y
            bottom_center_x = centroid_x

        left_seed = None
        right_seed = None

        search_rows = [
            bottom_center_y,
            search_row,
            int(h * 0.75),
            int(h * 0.65),
            centroid_y,
        ]
        search_rows = sorted(set(search_rows), key=lambda r: -r)

        for sr in search_rows:
            if sr < 0 or sr >= h:
                continue
            row_data = binary[sr, :]

            best_left = None
            best_right = None

            for col in range(center_col, max(center_col - half_range, 0), -1):
                if row_data[col] > 0:
                    best_left = (sr, col)
                    break

            for col in range(center_col, min(center_col + half_range, w)):
                if row_data[col] > 0:
                    best_right = (sr, col)
                    break

            if best_left is not None or best_right is not None:
                left_seed = best_left
                right_seed = best_right
                break

        if left_seed is None and right_seed is None:
            wide_range = w // 2
            for sr in search_rows[:3]:
                if sr < 0 or sr >= h:
                    continue
                row_data = binary[sr, :]

                for col in range(center_col, max(center_col - wide_range, 0), -1):
                    if row_data[col] > 0:
                        left_seed = (sr, col)
                        break

                for col in range(center_col, min(center_col + wide_range, w)):
                    if row_data[col] > 0:
                        right_seed = (sr, col)
                        break

                if left_seed is not None or right_seed is not None:
                    break

        if left_seed is None and right_seed is None:
            nearest_idx = np.argmin((ys - h * 0.7) ** 2 + (xs - center_col) ** 2 * 0.1)
            single_seed = (int(ys[nearest_idx]), int(xs[nearest_idx]))
            left_seed = single_seed
            right_seed = single_seed

        if (left_seed is not None and right_seed is not None and
                left_seed[1] > right_seed[1]):
            left_seed, right_seed = right_seed, left_seed

        if left_seed is not None and right_seed is not None:
            if abs(left_seed[1] - right_seed[1]) < 10:
                mid = (left_seed[1] + right_seed[1]) // 2
                left_seed = (left_seed[0], max(0, mid - 20))
                right_seed = (right_seed[0], min(w - 1, mid + 20))

        return left_seed, right_seed

    def _trace_up(self, binary, start_pos, visited=None, max_steps=None):
        if start_pos is None or binary[start_pos[0], start_pos[1]] == 0:
            return []

        if max_steps is None:
            max_steps = int(self.img_h * 0.75)

        if visited is None:
            visited = set()

        h, w = binary.shape
        boundary = []
        r, c = start_pos
        entry_dir = 4

        steps = 0
        while steps < max_steps:
            if r < 0 or r >= h or c < 0 or c >= w:
                break
            if (r, c) in visited:
                break
            if binary[r, c] == 0:
                break

            visited.add((r, c))
            boundary.append((r, c))

            search_start = (entry_dir + 6) % 8
            found_next = False

            for i in range(8):
                check_dir = (search_start + i) % 8
                dr, dc = DIRECTIONS[check_dir]
                nr, nc = r + dr, c + dc

                if 0 <= nr < h and 0 <= nc < w and binary[nr, nc] > 0 and (nr, nc) not in visited:
                    entry_dir = (check_dir + 4) % 8
                    r, c = nr, nc
                    found_next = True
                    break

            if not found_next:
                for dr in [-1, 0]:
                    for dc in [-1, 0, 1]:
                        if dr == 0 and dc == 0:
                            continue
                        nr, nc = r + dr, c + dc
                        if 0 <= nr < h and 0 <= nc < w and binary[nr, nc] > 0 and (nr, nc) not in visited:
                            r, c = nr, nc
                            entry_dir = 4
                            found_next = True
                            break
                    if found_next:
                        break

            if not found_next:
                break

            steps += 1

        return boundary

    def _build_centerline(self, left_edge, right_edge):
        centerline = []
        left_dict = {r: c for r, c in left_edge}
        right_dict = {r: c for r, c in right_edge}

        all_rows = sorted(set(left_dict.keys()) | set(right_dict.keys()))

        for row in all_rows:
            lc = left_dict.get(row)
            rc = right_dict.get(row)
            if lc is not None and rc is not None:
                centerline.append((row, (lc + rc) // 2))
            elif lc is not None:
                centerline.append((row, lc))
            elif rc is not None:
                centerline.append((row, rc))

        if len(centerline) < 3:
            return centerline

        smoothed = []
        hw = min(3, len(centerline) // 2)
        for i in range(len(centerline)):
            s = max(0, i - hw)
            e = min(len(centerline), i + hw + 1)
            cols = [c for _, c in centerline[s:e]]
            smoothed.append((centerline[i][0], int(np.median(cols))))

        return smoothed

    def _classify_line(self, left_edge, right_edge, gap_thresh=12):

        def count_gaps(edge):
            if len(edge) < 3:
                return 0, 0
            gaps = 0
            total_gap = 0
            cur_gap = 0
            for i in range(1, len(edge)):
                rd = abs(edge[i][0] - edge[i - 1][0])
                if rd > gap_thresh:
                    cur_gap += rd
                else:
                    if cur_gap > gap_thresh * 2:
                        gaps += 1
                        total_gap += cur_gap
                    cur_gap = 0
            if cur_gap > gap_thresh * 2:
                gaps += 1
                total_gap += cur_gap
            return gaps, total_gap

        lg, llg = count_gaps(left_edge)
        rg, rlg = count_gaps(right_edge)
        tg = lg + rg
        agl = (llg + rlg) / max(tg, 1)

        if tg >= 3 and agl > 20:
            return 'dashed', tg, agl
        elif tg >= 1:
            return 'partial_dashed', tg, agl
        else:
            return 'solid', 0, 0

    def _estimate_track_width(self, left_edge, right_edge):
        widths = []
        ld = {r: c for r, c in left_edge}
        rd = {r: c for r, c in right_edge}
        shared_rows = sorted(set(ld.keys()) & set(rd.keys()))
        for row in shared_rows[-20:]:
            w = abs(rd[row] - ld[row])
            if w > 5:
                widths.append(w)
        return float(np.mean(widths)) if widths else 80.0

    def _compute_control(self, centerline):
        cx = self.img_w / 2

        if len(centerline) < 5:
            return 0.0, 0.0, 0.0, 0.0

        n_near = max(3, int(len(centerline) * 0.35))
        near_field = centerline[-n_near:]

        weights = np.linspace(0.4, 1.0, len(near_field))
        lateral_err = np.mean([(c[1] - cx) * w for c, w in zip(near_field, weights)])

        heading_err = 0.0
        if len(near_field) >= 3:
            bot = near_field[-min(6, len(near_field)):]
            rows = np.array([p[0] for p in bot])
            cols = np.array([p[1] for p in bot])
            if np.std(rows) > 1:
                slope, _ = np.polyfit(rows, cols, 1)
                heading_err = math.atan(slope)

        curvature = 0.0
        if len(centerline) >= 9:
            fr = np.array([p[0] for p in centerline])
            fc = np.array([p[1] for p in centerline])
            if np.std(fr) > 2:
                coeffs = np.polyfit(fr, fc, 2)
                curvature = 2 * coeffs[0]

        expected_len = self.img_h * 0.5
        conf = min(1.0, len(centerline) / expected_len)

        return lateral_err, heading_err, curvature, conf

    def _compute_steering(self, lateral_err, heading_err, curvature, confidence):

        d_heading = heading_err - self.last_heading_error
        self.last_heading_error = heading_err

        self.integral_error += lateral_err * self.Ki_integral
        self.integral_error = np.clip(self.integral_error, -self.max_integral, self.max_integral)

        steer = (self.Kp_lateral * lateral_err +
                 self.Kp_heading * heading_err * confidence +
                 self.Kd_heading * d_heading +
                 self.Kp_curve * curvature * confidence +
                 self.integral_error)

        steer = np.clip(steer, -0.25, 0.25)

        self.last_steer = self.steer_alpha * steer + (1 - self.steer_alpha) * self.last_steer
        return self.last_steer

    def process_frame(self, bgr_image):
        binary, resized = self._preprocess(bgr_image)

        seed_row = int(self.img_h * 0.60)
        seed_col = self.img_w // 2
        left_seed, right_seed = self._find_seeds(binary, seed_row, seed_col)

        if left_seed is None and right_seed is None:
            return {
                'steer': self.last_steer * 0.7,
                'confidence': 0.0,
                'line_type': 'lost',
                'lateral_error': 0,
                'heading_error': 0,
                'curvature': 0,
                'centerline': [],
                'left_edge': [],
                'right_edge': [],
                'track_width': 0,
                'debug_image': self._draw_debug(resized, None),
                'binary_mask': binary,
            }

        visited = set()
        left_edge = self._trace_up(binary, left_seed, visited)
        right_edge = self._trace_up(binary, right_seed, visited)

        centerline = self._build_centerline(left_edge, right_edge)
        line_type, gap_count, avg_gap = self._classify_line(left_edge, right_edge)
        lateral_err, heading_err, curve, conf = self._compute_control(centerline)
        steer = self._compute_steering(lateral_err, heading_err, curve, conf)

        result = {
            'steer': steer,
            'confidence': conf,
            'line_type': line_type,
            'gap_count': gap_count,
            'avg_gap': avg_gap,
            'lateral_error': lateral_err,
            'heading_error': math.degrees(heading_err),
            'curvature': curve,
            'centerline': centerline,
            'left_edge': left_edge,
            'right_edge': right_edge,
            'track_width': self._estimate_track_width(left_edge, right_edge),
            'seed_left': left_seed,
            'seed_right': right_seed,
            'binary_mask': binary,
        }

        result['debug_image'] = self._draw_debug(resized, result)
        return result

    def _draw_debug(self, img, result):
        debug = img.copy()
        if result is None:
            cv2.putText(debug, "NO LINE", (10, 30),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            return debug

        for r, c in result['left_edge']:
            debug[r, c] = [255, 100, 100]
        for r, c in result['right_edge']:
            debug[r, c] = [100, 255, 100]
        for r, c in result['centerline']:
            debug[r, c] = [100, 100, 255]

        if len(result['centerline']) >= 2:
            pts = np.array(result['centerline'], np.int32)
            cv2.polylines(debug, [pts], False, (255, 100, 255), 2)

        if result.get('seed_left'):
            cv2.circle(debug, (result['seed_left'][1], result['seed_left'][0]), 6, (0, 0, 255), -1)
        if result.get('seed_right'):
            cv2.circle(debug, (result['seed_right'][1], result['seed_right'][0]), 6, (0, 255, 0), -1)

        cx = self.img_w // 2
        cv2.line(debug, (cx, 0), (cx, self.img_h), (255, 255, 0), 1)

        info = [
            f"type={result['line_type']} conf={result['confidence']:.2f}",
            f"steer={result['steer']:+.4f} hd={result['heading_error']:+.1f}deg",
            f"width={result['track_width']:.0f}px",
            f"edges: L={len(result['left_edge'])} R={len(result['right_edge'])} C={len(result['centerline'])}",
        ]
        if result['gap_count'] > 0:
            info.append(f"gaps={result['gap_count']} avg={result['avg_gap']:.0f}")

        for i, txt in enumerate(info):
            cv2.putText(debug, txt, (10, 25 + i * 20),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)

        return debug

    def reset(self):
        self.last_heading_error = 0.0
        self.integral_error = 0.0
        self.last_steer = 0.0
