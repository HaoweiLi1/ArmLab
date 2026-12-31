"""Standalone height-based detector for the tops of block stacks."""

import numpy as np
import cv2


class BlockDetector:
    def __init__(
        self,
        img_size,
        depth_limit,
        small_block_size=25,
        large_block_size=38,
        max_block_num=6,
        depth_margin=2,
    ):
        self.depth_limit = depth_limit
        self.max_block_num = max_block_num
        self.img_size = img_size
        self.boarder_pos = np.array([[187, 116], [1083, 720]])
        self.base_pos = np.array([[537, 424], [725, 720]])

        mask_positions = {
            "positive_mask_pos": [[0, 520], [1280, 720]],
            "upper_area_mask_pos": [[0, 0], [1280, 520]],
            "neg_left_mask_pos": [[487, 543], [1280, 720]],
            "neg_right_mask_pos": [[0, 543], [725, 720]],
        }

        self.positive_mask_pos = np.array(mask_positions["positive_mask_pos"])
        self.upper_area_mask_pos = np.array(mask_positions["upper_area_mask_pos"])
        self.neg_left_mask_pos = np.array(mask_positions["neg_left_mask_pos"])
        self.neg_right_mask_pos = np.array(mask_positions["neg_right_mask_pos"])
        self.area_masks = [self.positive_mask_pos, self.neg_left_mask_pos, self.neg_right_mask_pos]

        self.working_space = self.gen_working_space()
        self.current_working_space = self.working_space[0]
        self.small_block_size = small_block_size
        self.large_block_size = large_block_size
        self.depth_margin = depth_margin

        self.mask_all_blocks = None
        self.mask_hierarchy = None
        self.top_centers = None
        self.img_raw_depth = None
        self.img_raw_rgb = None

        self.offset_kx = 0.025
        self.offset_ky = 0.035

        self.colors = {
            "red": [(121, 128, 30), (181, 256, 256)],
            "orange": [(5, 50, 30), (15, 256, 256)],
            "yellow": [(20, 50, 30), (27, 256, 256)],
            "green": [(60, 50, 30), (80, 256, 256)],
            "blue": [(100, 50, 30), (110, 256, 256)],
            "purple": [(110, 50, 30), (160, 128, 128)],
        }

    def gen_depth_mask(self, img_depth, depth_lower, depth_upper):

        return cv2.bitwise_and(
            cv2.inRange(img_depth, depth_lower, depth_upper), self.current_working_space[1]
        )

    def gen_working_space(self):
        """Build the full board mask and the two lower work areas."""

        def draw_working_space(base_mask_positions):
            working_space = np.zeros(self.img_size, dtype=np.uint8)
            cv2.rectangle(
                working_space,
                tuple(self.boarder_pos[0]),
                tuple(self.boarder_pos[1]),
                255,
                cv2.FILLED,
            )
            cv2.rectangle(
                working_space, tuple(self.base_pos[0]), tuple(self.base_pos[1]), 0, cv2.FILLED
            )

            for mask_pos in base_mask_positions:
                cv2.rectangle(working_space, tuple(mask_pos[0]), tuple(mask_pos[1]), 0, cv2.FILLED)

            return working_space

        working_space_pos = draw_working_space([])
        working_space_neg_left = draw_working_space(
            [self.neg_left_mask_pos, self.upper_area_mask_pos]
        )
        working_space_neg_right = draw_working_space(
            [self.neg_right_mask_pos, self.upper_area_mask_pos]
        )

        return [(0, working_space_pos), (1, working_space_neg_left), (2, working_space_neg_right)]

    def find_centers_hierarchy(self, img_depth):
        """Return top contours, rotated rectangles and corrected centers."""
        # Express depth as height above the reference surface.
        img_depth = self.depth_limit - img_depth
        self.img_raw_depth = img_depth

        lower_depth_all = 0 - self.depth_margin
        upper_depth_all = self.max_block_num * self.large_block_size + self.depth_margin

        self.mask_all_blocks = self.gen_depth_mask(img_depth, lower_depth_all, upper_depth_all)

        contours_depth_all, _ = cv2.findContours(
            self.mask_all_blocks, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE
        )
        contours_depth_all = self._filter_contours(contours_depth_all)

        top_rects = []
        top_centers = []
        top_contours = []

        for cnt in contours_depth_all:
            max_height, filled_pixels = self.find_max_height(cnt)

            lower_bound = max(0, int(max_height - 4 * self.depth_margin))
            upper_bound = int(max_height + 4 * self.depth_margin)

            cnt_mask = np.zeros(self.img_size, dtype=np.uint8)
            cnt_mask[np.array(filled_pixels).T[0], np.array(filled_pixels).T[1]] = 255

            top_block_mask = (
                self.gen_depth_mask(self.img_raw_depth, lower_bound, upper_bound) * cnt_mask
            )

            top_cnt, _ = cv2.findContours(top_block_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)

            rect = cv2.minAreaRect(top_cnt[0])
            center = np.int64(rect[0])

            top_centers.append(self.compensate_offset_center(center))
            top_rects.append(self.compensate_offset_rect(rect))
            top_contours.append(top_cnt[0].squeeze())

        return top_contours, top_rects, top_centers

    def retrieve_area_color(self, hsv_image, contour):
        mask = np.zeros(hsv_image.shape[:2], dtype="uint8")

        try:
            cv2.drawContours(mask, [contour], -1, 255, -1)
        except cv2.error as e:
            print(f"Error drawing contour: {e}")
            return "unknown"

        mean_hsv = cv2.mean(hsv_image, mask=mask)[:3]

        detected_color = "unknown"
        for color_name, (lower, upper) in self.colors.items():
            if (
                lower[0] <= mean_hsv[0] <= upper[0]
                and lower[1] <= mean_hsv[1] <= upper[1]
                and lower[2] <= mean_hsv[2] <= upper[2]
            ):
                detected_color = color_name
                break
        return detected_color

    def classify_block_size(self, area):

        if area >= 1000:
            return "Large"
        else:
            return "Small"

    def compensate_offset_center(self, center):
        """Shift the center radially outward and clip it to the 1280 × 720 frame."""
        offset_x = int(np.abs(center[0] - 640) * self.offset_kx)
        offset_y = int(np.abs(center[1] - 360) * self.offset_ky)

        new_x = center[0] + offset_x if center[0] > 640 else center[0] - offset_x
        new_x = max(0, min(1279, new_x))

        new_y = center[1] + offset_y if center[1] > 360 else center[1] - offset_y
        new_y = max(0, min(719, new_y))

        return new_x, new_y

    def compensate_offset_rect(self, rect):
        new_rect = list(rect)
        new_rect[0] = self.compensate_offset_center(rect[0])

        return tuple(new_rect)

    def find_max_height(self, cnt):
        """Return the most frequent integer height and the pixels inside the contour."""
        filled_pixels = self.find_pxl_inside_cnt(cnt)

        heights = [self.img_raw_depth[x, y] for x, y in filled_pixels]
        # Use the mode so that isolated high pixels do not define the top surface.
        max_height = np.argmax(np.bincount(np.array(heights, dtype=np.int32)))

        return max_height, filled_pixels

    def find_pxl_inside_cnt(self, cnt):

        canvas = np.zeros(self.img_size, dtype=np.uint8)
        cv2.drawContours(canvas, [cnt], -1, color=255, thickness=-1)

        filled_pixels = np.column_stack(np.where(canvas != 0))

        return filled_pixels

    def set_img_rgb(self, img_rgb):
        self.img_raw_rgb = img_rgb

    @staticmethod
    def _filter_contours(contours, thresh_area=200):
        return [cnt for cnt in contours if cv2.contourArea(cnt) >= thresh_area]
