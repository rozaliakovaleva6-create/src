#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
import json
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo


class TrashStereoSBS_WLS:
    def __init__(self):
        rospy.init_node('trash_stereo_sbs_wls', anonymous=False)
        self.bridge = CvBridge()

        self.downscale = rospy.get_param("~downscale", 3)
        self.frame_skip = rospy.get_param("~frame_skip", 0)

        calib_file = rospy.get_param(
            "~calibration_file",
            "$(find stereo_usb)/config/stereocamera_final.json"
        )

        if "$" in calib_file:
            import rospkg
            calib_file = calib_file.replace(
                "$(find stereo_usb)",
                rospkg.RosPack().get_path("stereo_usb")
            )

        self.load_calibration(calib_file)

        # ---------- StereoSGBM ----------
        num_disp = 96 if self.downscale <= 3 else 64
        num_disp = (num_disp // 16) * 16

        self.sgbm = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=num_disp,
            blockSize=5,
            P1=8 * 3 * 25,
            P2=32 * 3 * 25,
            preFilterCap=31,
            uniquenessRatio=10,
            speckleWindowSize=100,
            speckleRange=2,
            disp12MaxDiff=1,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY
        )

        # ---------- WLS ----------
        try:
            self.wls = cv2.ximgproc.createDisparityWLSFilter(self.sgbm)
            right_matcher = cv2.ximgproc.createRightMatcher(self.sgbm)
            self.right_matcher = right_matcher

            self.wls.setLambda(8000.0)
            self.wls.setSigmaColor(1.2)

            self.use_wls = True
            rospy.loginfo("[OK] WLS включён — качество топ!")
        except:
            self.use_wls = False
            rospy.logwarn("[WARN] WLS недоступен")

        # Publishers
        self.pub_left_rect = rospy.Publisher("/stereo/left/image_rect_color", Image, queue_size=1)
        self.pub_right_rect = rospy.Publisher("/stereo/right/image_rect_color", Image, queue_size=1)
        self.pub_disp = rospy.Publisher("/stereo/disparity", Image, queue_size=1)
        self.pub_left_info = rospy.Publisher("/stereo/left/camera_info", CameraInfo, queue_size=1)
        self.pub_right_info = rospy.Publisher("/stereo/right/camera_info", CameraInfo, queue_size=1)

        rospy.Subscriber(
            "/stereo/sbs_image_raw",
            Image,
            self.process_frame,
            queue_size=1,
            buff_size=2**26,
            tcp_nodelay=True
        )

        rospy.loginfo(f"Stereo Processor WLS started | {self.target_w}x{self.target_h}")

        self.frame_count = 0

    # ----------------------------------------------------------------------
    def process_frame(self, msg):
        self.frame_count += 1
        if self.frame_skip and self.frame_count % (self.frame_skip + 1) != 0:
            return

        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")

        left = frame[:, :1280]
        right = frame[:, 1280:]

        if self.downscale > 1:
            left = cv2.resize(left, (self.target_w, self.target_h))
            right = cv2.resize(right, (self.target_w, self.target_h))

        left_r = cv2.remap(left, self.map1x, self.map1y, cv2.INTER_LINEAR)
        right_r = cv2.remap(right, self.map2x, self.map2y, cv2.INTER_LINEAR)

        gl = cv2.cvtColor(left_r, cv2.COLOR_BGR2GRAY)
        gr = cv2.cvtColor(right_r, cv2.COLOR_BGR2GRAY)

        disp_l = self.sgbm.compute(gl, gr)

        if self.use_wls:
            disp_r = self.right_matcher.compute(gr, gl)
            disp = self.wls.filter(disp_l, gl, None, disp_r)
        else:
            disp = disp_l

        disp = disp.astype(np.float32) / 16.0
        disp[disp < 0] = 0

        # ---------- COLOR MAP ----------
        disp_norm = np.uint8(np.clip(disp * 4, 0, 255))
        disp_color = cv2.applyColorMap(disp_norm, cv2.COLORMAP_JET)

        stamp = msg.header.stamp

        self.pub_left_rect.publish(self.bridge.cv2_to_imgmsg(left_r, "bgr8"))
        self.pub_right_rect.publish(self.bridge.cv2_to_imgmsg(right_r, "bgr8"))
        self.pub_disp.publish(self.bridge.cv2_to_imgmsg(disp_color, "bgr8"))

        self.left_info.header.stamp = stamp
        self.right_info.header.stamp = stamp
        self.pub_left_info.publish(self.left_info)
        self.pub_right_info.publish(self.right_info)

    # ----------------------------------------------------------------------
    def load_calibration(self, path):
        with open(path) as f:
            data = json.load(f)

        Kl = np.array(data["Kl"])
        Kr = np.array(data["Kr"])
        Dl = np.array(data["Dl"]).ravel()
        Dr = np.array(data["Dr"]).ravel()
        R = np.array(data["R"])
        T = np.array(data["T"]).ravel()
        w0, h0 = data["imSize"]

        self.target_w = w0 // self.downscale
        self.target_h = h0 // self.downscale

        scale_x = self.target_w / w0
        scale_y = self.target_h / h0

        Kl_s = Kl.copy(); Kr_s = Kr.copy()
        Kl_s[0,0] *= scale_x; Kl_s[0,2] *= scale_x
        Kl_s[1,1] *= scale_y; Kl_s[1,2] *= scale_y
        Kr_s[0,0] *= scale_x; Kr_s[0,2] *= scale_x
        Kr_s[1,1] *= scale_y; Kr_s[1,2] *= scale_y

        T_s = T.copy()
        T_s[0] *= scale_x

        R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(
            Kl_s, Dl, Kr_s, Dr,
            (self.target_w, self.target_h), R, T_s, alpha=0
        )

        self.map1x, self.map1y = cv2.initUndistortRectifyMap(
            Kl_s, Dl, R1, P1, (self.target_w, self.target_h), cv2.CV_32FC1
        )
        self.map2x, self.map2y = cv2.initUndistortRectifyMap(
            Kr_s, Dr, R2, P2, (self.target_w, self.target_h), cv2.CV_32FC1
        )

        self.left_info = self.make_info(P1, Dl, (self.target_w, self.target_h), "left_optical")
        self.right_info = self.make_info(P2, Dr, (self.target_w, self.target_h), "right_optical")

    def make_info(self, P, D, size, frame):
        info = CameraInfo()
        info.header.frame_id = frame
        info.width, info.height = size
        info.distortion_model = "plumb_bob"
        info.D = list(D[:5]) + [0.0]*(5-len(D[:5]))
        info.K = [P[0,0], 0, P[0,2], 0, P[1,1], P[1,2], 0, 0, 1]
        info.R = [1,0,0, 0,1,0, 0,0,1]
        info.P = list(P.flatten())
        return info


if __name__ == "__main__":
    try:
        TrashStereoSBS_WLS()   # НЕ вызываем init_node — он уже был в __init__
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
