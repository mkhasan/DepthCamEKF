//
// Created by Hasan on 11/28/26.
//

#include "FeatureModel.h"


#include "Log.h"

#include  <sstream>



using namespace std;
using namespace Log;

#include "src/main/support/eigen_util.h"

depth_cam_3_dof::FeatureModel::FeatureModel(int measurement_size, int feature_state_size,
                                          int graphics_state_size, Camera *camera, MotionModel *motion_model) :
    kMeasurementSize_(measurement_size),
    kFeatureStateSize_(feature_state_size),
    kGraphicsStateSize_(graphics_state_size)
{
    camera_ = camera;
    motion_model_ = motion_model;

    yigraphicsRES_.resize(kGraphicsStateSize_);
    yigraphicsRES_.setZero();
    zeroedyigraphicsRES_.resize(kGraphicsStateSize_);
    zeroedyigraphicsRES_.setZero();
    zeroedyiRES_.resize(kFeatureStateSize_);
    zeroedyiRES_.setZero();
    PyiyigraphicsRES_.resize(kGraphicsStateSize_,kGraphicsStateSize_);
    PyiyigraphicsRES_.setZero();
    PzeroedyigraphicsRES_.resize(kGraphicsStateSize_,kGraphicsStateSize_);
    PzeroedyigraphicsRES_.setZero();
    RiRES_.resize(kMeasurementSize_,kMeasurementSize_);
    RiRES_.setZero();
    SiRES_.resize(kMeasurementSize_,kMeasurementSize_);
    SiRES_.setZero();
    dzeroedyi_by_dxpRES_.resize(kFeatureStateSize_,motion_model_->kPositionStateSize_);
    dzeroedyi_by_dxpRES_.setZero();
    dzeroedyi_by_dyiRES_.resize(kFeatureStateSize_,kFeatureStateSize_);
    dzeroedyi_by_dyiRES_.setZero();
}

depth_cam_3_dof::FeatureModel::~FeatureModel()
{
}

void depth_cam_3_dof::FeatureModel::func_Si(const Eigen::MatrixXd &Pxx, const Eigen::MatrixXd &Pxyi,
                                          const Eigen::MatrixXd &Pyiyi, const Eigen::MatrixXd &dhi_by_dxv,
                                          const Eigen::MatrixXd &dhi_by_dyi, const Eigen::MatrixXd &Ri) {
    // Zero SiRES and add bits on
    SiRES_.setZero();

    SiRES_ += dhi_by_dxv * Pxx * dhi_by_dxv.transpose();

    Eigen::MatrixXd Temp_MM1 = dhi_by_dxv * Pxyi * dhi_by_dyi.transpose();
    SiRES_ += Temp_MM1;

    SiRES_ += Temp_MM1.transpose();

    SiRES_ += dhi_by_dyi * Pyiyi * dhi_by_dyi.transpose();

    SiRES_ += Ri;

}

void depth_cam_3_dof::FeatureModel::func_yigraphics_and_Pyiyigraphics(const Eigen::VectorXd &yi,
                                                                    const Eigen::MatrixXd &Pyiyi)
{
    // The graphics representation is the same as the state
    yigraphicsRES_ = yi;
    PyiyigraphicsRES_ = Pyiyi;
}

void depth_cam_3_dof::FeatureModel::func_zeroedyigraphics_and_Pzeroedyigraphics(
    const Eigen::VectorXd &yi, const Eigen::VectorXd &xv, const Eigen::MatrixXd &Pxx,
    const Eigen::MatrixXd &Pxyi, const Eigen::MatrixXd &Pyiyi)
{
    motion_model_->func_xp(xv);

    func_zeroedyi_and_dzeroedyi_by_dxp_and_dzeroedyi_by_dyi(yi, motion_model_->xpRES_);
    zeroedyigraphicsRES_ = zeroedyiRES_;

    Eigen::MatrixXd dzeroedyigraphics_by_dxv = dzeroedyi_by_dxpRES_ * motion_model_->dxp_by_dxvRES_;

    PzeroedyigraphicsRES_ = dzeroedyigraphics_by_dxv * Pxx * dzeroedyigraphics_by_dxv.transpose() +
                            dzeroedyi_by_dyiRES_ * Pxyi.transpose() * dzeroedyigraphics_by_dxv.transpose() +
                            dzeroedyigraphics_by_dxv * Pxyi * dzeroedyi_by_dyiRES_.transpose() +
                            dzeroedyi_by_dyiRES_ * Pyiyi * dzeroedyi_by_dyiRES_.transpose();
}

void depth_cam_3_dof::FeatureModel::func_Ri(const Eigen::VectorXd &hi)
{
    RiRES_ = camera_->MeasurementNoise(hi);
}