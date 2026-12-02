//
// Created by Hasan on 11/28/26.
//

#include "DepthCamFeatureModel.h"
#include "Log.h"
#include "src/main/support/eigen_util.h"

using namespace Log;

depth_cam_3_dof::DepthCamFeatureModel::DepthCamFeatureModel(int measurement_size, int feature_state_size,
                                                  int graphics_state_size, Camera *camera,
                                                  MotionModel *motion_model) :
    FeatureModel(measurement_size, feature_state_size, graphics_state_size, camera, motion_model),
    kMaximumLengthRatio_(2.0),
    kMaximumAngleDifference_(M_PI * 45.0 / 180.0),
    kImageSearchBoundary_(20.0)
{
    yiRES_.resize(feature_state_size);
    yiRES_.setZero();
    dyi_by_dxpRES_.resize(feature_state_size,motion_model_->kPositionStateSize_);
    dyi_by_dxpRES_.setZero();
    dyi_by_dhiRES_.resize(feature_state_size,measurement_size);


    hiRES_.resize(measurement_size);
    hiRES_.setZero();
    nuiRES_.resize(measurement_size);
    nuiRES_.setZero();
    dhi_by_dxpRES_.resize(measurement_size,motion_model->kPositionStateSize_);
    dhi_by_dxpRES_.setZero();
    dhi_by_dyiRES_.resize(measurement_size,feature_state_size);
    dhi_by_dyiRES_.setZero();

}

depth_cam_3_dof::DepthCamFeatureModel::~DepthCamFeatureModel()
{
}

void depth_cam_3_dof::DepthCamFeatureModel::func_zeroedyi_and_dzeroedyi_by_dxp_and_dzeroedyi_by_dyi(
    const Eigen::VectorXd &yi, const Eigen::VectorXd &xp)
{
    // Extract cartesian and quaternion components of xp
    motion_model_->func_r(xp);
    motion_model_->func_phi(xp);

    Eigen::Vector3d yWiminusrW = yi - motion_model_->rRES_;

    //Eigen::Quaterniond qRW = motion_model_->qRES_.inverse();
    //Eigen::Matrix4d dqRW_by_dq = dqbar_by_dq();
    auto phiRW = -1.0 * motion_model_->phiRES_;

    // Rotation RRW
    Eigen::Matrix3d RRW = Eigen::AngleAxisd(phiRW, Eigen::Vector3d::UnitY()).toRotationMatrix(); //qRW.toRotationMatrix();

    // Position of feature relative to robot in robot frame
    Eigen::Vector3d zeroedyi = RRW * yWiminusrW;
    zeroedyiRES_ = zeroedyi;

    // Now calculate Jacobians
    // dzeroedyi_by_dyi is RRW
    dzeroedyi_by_dyiRES_ = RRW;

    // dzeroedyi_by_dxp has 2 partitions:
    // dzeroedyi_by_dr (3 * 3)
    // dzeroedyi_by_dq (3 * 4)
    Eigen::Matrix3d dzeroedyi_by_dr = RRW;
    dzeroedyi_by_dr *= -1.0;    // jacobian of RRW*(yi - motion_model_->rRES_) wrt motion_model_->rRES_

    // https://chatgpt.com/share/6b0a978c-587c-83ee-b2d7-2e8b16b7fb60
    Eigen::Matrix<double, 3, 1> dzeroedyi_by_phiWR(-yWiminusrW(0)*sin(phiRW) + yWiminusrW(2)*cos(phiRW),
                                                    0,
                                                    -yWiminusrW(0)*cos(phiRW) - yWiminusrW(2)*sin(phiRW) );
    dzeroedyi_by_phiWR *= -1.0;     // since zeroedyi was formed using RRW not RWR
    // Eigen::Matrix<double, 3, 4> dzeroedyi_by_dqRW = dRq_times_a_by_dq(qRW, yWiminusrW);
    // Eigen::Matrix<double, 3, 4> dzeroedyi_by_dq = dzeroedyi_by_dqRW * dqRW_by_dq;

    dzeroedyi_by_dxpRES_.block(0, 0, 3, 3) = dzeroedyi_by_dr;
    dzeroedyi_by_dxpRES_.block(0, 3, 3, 1) = dzeroedyi_by_phiWR;
    //dzeroedyi_by_dxpRES_.block(0, 3, 3, 4) = dzeroedyi_by_dq;
}

int depth_cam_3_dof::DepthCamFeatureModel::visibility_test(const Eigen::VectorXd &xp,
                                                     const Eigen::VectorXd &yi,
                                                     const Eigen::VectorXd &xp_orig,
                                                     const Eigen::VectorXd &hi)
{
    int cant_see_flag = 0;

    // Test image boundaries
    if (hi(0) < 0.0 + kImageSearchBoundary_ ||
        hi(0) > (double)(camera_->width_ - 1 - kImageSearchBoundary_)) {
        cant_see_flag |= kLeftRightFail_;
    }
    if (hi(1) < 0.0 + kImageSearchBoundary_ ||
        hi(1) > (double)(camera_->height_ - 1 - kImageSearchBoundary_)) {
        cant_see_flag |= kUpDownFail_;
    }

    // Do tests on length and angle of predicted view

    // hLWi is current predicted vector from head to feature in
    // world frame

    // This function gives relative position of feature
    func_zeroedyi_and_dzeroedyi_by_dxp_and_dzeroedyi_by_dyi(yi, xp);

    // Test the feature's not behind the camera (because projection
    // may do strange things)
    if (zeroedyiRES_(2) <= 0.01) {
        cant_see_flag |= kBehindCameraFail_;
    }

    motion_model_->func_phi(xp);

    Eigen::Matrix3d RWR = Eigen::AngleAxisd(motion_model_->phiRES_, Eigen::Vector3d::UnitY()).toRotationMatrix();


    Eigen::Vector3d hLWi = RWR * Eigen::Vector3d(zeroedyiRES_);

    // hLWi_orig is vector from head to feature in world frame
    // WHEN THAT FEATURE WAS FIRST MEASURED: i.e. when the image
    // patch was saved
    func_zeroedyi_and_dzeroedyi_by_dxp_and_dzeroedyi_by_dyi(yi, xp_orig);

    motion_model_->func_phi(xp_orig);
    Eigen::Matrix3d RWR_orig = Eigen::AngleAxisd(motion_model_->phiRES_, Eigen::Vector3d::UnitY()).toRotationMatrix();

    Eigen::Vector3d hLWi_orig = RWR_orig * Eigen::Vector3d(zeroedyiRES_);

    // Compare hLWi and hLWi_orig for length and orientation
    double mod_hLWi = hLWi.norm();
    double mod_hLWi_orig = hLWi_orig.norm();

    double length_ratio = mod_hLWi / (mod_hLWi_orig+0.001);

    if (length_ratio > kMaximumLengthRatio_ ||
        length_ratio < (1.0 / kMaximumLengthRatio_)) {
        cant_see_flag |= kDistanceFail_;
    }

    double dot_prod = hLWi.dot(hLWi_orig);

    double angle = acos(dot_prod / (mod_hLWi * mod_hLWi_orig));
    angle = (angle >= 0.0 ? angle : -angle);  // Make angle positive

    if (angle > kMaximumAngleDifference_) {
        cant_see_flag |= kAngleFail_;
    }

    return cant_see_flag;   // 0 if OK, otherwise error code
}

double depth_cam_3_dof::DepthCamFeatureModel::selection_score(const Eigen::MatrixXd &Si)
{
    // Return the trace of the innovation covariance
    return Si.trace();
}

void depth_cam_3_dof::DepthCamFeatureModel::func_hi_and_dhi_by_dxp_and_dhi_by_dyi(const Eigen::VectorXd &yi,
                                                                            const Eigen::VectorXd &xp)
{
    // This function gives relative position of feature: also call this hR
    // (vector from camera to feature in robot frame)
    func_zeroedyi_and_dzeroedyi_by_dxp_and_dzeroedyi_by_dyi(yi, xp);


    // Project this into the image using our camera
    hiRES_.segment(0, 2) = camera_->Project(zeroedyiRES_);
    hiRES_(2) = zeroedyiRES_(2);

    //log(Level::DEBUG, "hiRES_: \n%s", MatStr(hiRES_).c_str());
    // And ask the camera what the Jacobian of this projection was
    Eigen::MatrixXd dhi_by_dzeroedyi(3,3);
    Eigen::Matrix<double, 1, 3> temp(0.0, 0.0, 1.0);

    dhi_by_dzeroedyi.block(0, 0, 2, 3) = camera_->ProjectionJacobian();
    dhi_by_dzeroedyi.block(2, 0, 1, 3) = temp;

    // log(Level::DEBUG, "zeroedyiRES_: \n%s", MatStr(zeroedyiRES_).c_str());
    // log(Level::DEBUG, "dhi_by_dzeroedyi: \n%s", MatStr(dhi_by_dzeroedyi).c_str());

    // Form the required Jacobians
    dhi_by_dxpRES_ = dhi_by_dzeroedyi * dzeroedyi_by_dxpRES_;
    dhi_by_dyiRES_ = dhi_by_dzeroedyi * dzeroedyi_by_dyiRES_;
    // log(Level::DEBUG, "dhi_by_dyi: \n%s", MatStr(dhi_by_dzeroedyi).c_str());
    // log(Level::DEBUG, "dhi_by_dxpRES_: \n%s", MatStr(dhi_by_dxpRES_).c_str());
}

void depth_cam_3_dof::DepthCamFeatureModel::func_nui(const Eigen::VectorXd &hi, const Eigen::VectorXd &zi)
{
    nuiRES_ = zi - hi;
}

void depth_cam_3_dof::DepthCamFeatureModel::func_yi_and_dyi_by_dxp_and_dyi_by_dhi_and_Ri(const Eigen::VectorXd &hi, const Eigen::VectorXd &xp) {
    Eigen::Vector3d hLRi = camera_->Unproject(hi.segment(0,2));
    const double depth = hi(2);

    Eigen::Vector3d hLhatRi = hLRi;
    hLhatRi.normalize();

    Eigen::Matrix<double, 3, 3> dhLhatRi_by_dhLRi = dvnorm_by_dv(hLRi);


    motion_model_->func_phi(xp);
    Eigen::Matrix3d RWR = Eigen::AngleAxisd(motion_model_->phiRES_, Eigen::Vector3d::UnitY()).toRotationMatrix();
    Eigen::Vector3d hLhatWi(RWR * hLhatRi);

    // Extract rW from xp
    motion_model_->func_r(xp);

    // And form ypiRES
    yiRES_ = motion_model_->rRES_ + depth*hLhatWi;

    // dyi_by_dxp = (drWi_by_dr+depth*dhLhatWi_by_dr     drWi_by_dq+depth*dhLhatWi_by_dq    )

    //             = (I+0              0+depth*dhLhatWi_by_dq             )


    // hLhatWi = RWR * hLhatRi
    // => dhLhatWi_by_dq = d/dq ( R(qWR) * hLhatRi)
    Eigen::Matrix<double, 3, 1> dhLhatWi_by_phiWR(-hLhatRi(0)*sin(motion_model_->phiRES_) + hLhatRi(2)*cos(motion_model_->phiRES_),
                                                0,
                                                -hLhatRi(0)*cos(motion_model_->phiRES_) - hLhatRi(2)*sin(motion_model_->phiRES_) );
    //Eigen::Matrix<double, 3, 4> dhLhatWi_by_dq = dRq_times_a_by_dq(motion_model_->qRES_, hLhatRi);


    // Put dypi_by_dxp together
    dyi_by_dxpRES_.setZero();
    dyi_by_dxpRES_(0,0) = 1.0;
    dyi_by_dxpRES_(1,1) = 1.0;
    dyi_by_dxpRES_(2,2) = 1.0;
    dyi_by_dxpRES_.block(0,3, 3, 1) = depth*dhLhatWi_by_phiWR;

    // dyi_by_dhi = (drWi_by_dhi + depth * dhLhatWi_by_dhi    )
    //             = (0        + depth * dhLhatWi_by_dhi      )

    // hLhatWi = RWR * hLhatRi
    // Need to work out derivative for this
    // dhLhatWi_by_dhi = RWR * dhLhatRi_by_dhLRi * dhLRi_by_dhi

    Eigen::MatrixXd dhLhatWi_by_dhi(3,2);
    dhLhatWi_by_dhi = RWR * dhLhatRi_by_dhLRi * camera_->UnprojectionJacobian();

    // dyi_by_depth = hLhatWi because yiRES_ + motion_model_->rRES_ + depth*hLhatWi;

    dyi_by_dhiRES_.setZero();
    dyi_by_dhiRES_.block(0, 0, 3, 2) = depth * dhLhatWi_by_dhi;
    dyi_by_dhiRES_.block(0, 2, 3, 1) = hLhatWi;

    // And construct Ri
    func_Ri(hi.segment(0,2));
}

Eigen::Matrix3d depth_cam_3_dof::DepthCamFeatureModel::dvnorm_by_dv(Eigen::Vector3d v) {
    Eigen::Matrix3d M;

    double vv = sqrt(v(0)*v(0) + v(1)*v(1) + v(2)*v(2));

    // We can use dqi_by_dqi and dqi_by_dqj functions because they are the same
    M << dqi_by_dqi(v(0), vv),
        dqi_by_dqj(v(0), v(1), vv),
        dqi_by_dqj(v(0), v(2), vv),

        dqi_by_dqj(v(1), v(0), vv),
        dqi_by_dqi(v(1), vv),
        dqi_by_dqj(v(1), v(2), vv),

        dqi_by_dqj(v(2), v(0), vv),
        dqi_by_dqj(v(2), v(1), vv),
        dqi_by_dqi(v(2), vv);

    return M;
}

// Auxiliary functions used by dqnorm_by_dq()
// Value of diagonal element of Jacobian
double depth_cam_3_dof::DepthCamFeatureModel::dqi_by_dqi(double qi, double qq)
{
    return (1 - qi*qi / (qq*qq)) / qq;
}

// Value of off-diagonal element of Jacobian
double depth_cam_3_dof::DepthCamFeatureModel::dqi_by_dqj(double qi, double qj, double qq)
{
    return -qi * qj / (qq*qq*qq);
}