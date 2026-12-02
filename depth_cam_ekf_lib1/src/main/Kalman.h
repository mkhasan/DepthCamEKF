//
// Created by mecasys on 11/30/26.
//

#ifndef DEPTHCAMEKF_KALMAN_H
#define DEPTHCAMEKF_KALMAN_H

#include <Eigen/Eigen>

#include "DepthCam3DofSLAM.h"
namespace depth_cam_3_dof {

    class Kalman {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        Kalman();
        ~Kalman();

        void KalmanFilterPredict(DepthCam3DofSLAM *depth_cam_3dof_slam, Eigen::Vector3d &u);
        void KalmanFilterUpdate(DepthCam3DofSLAM *depth_cam_3dof_slam);
    };
}


#endif //DEPTHCAMEKF_KALMAN_H