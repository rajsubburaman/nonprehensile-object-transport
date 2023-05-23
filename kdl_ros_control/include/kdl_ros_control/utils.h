#ifndef UTILS_H
#define UTILS_H

#include "kdl/frames.hpp"
#include "kdl/jacobian.hpp"
#include "kdl_ros_control/alglib/ap.h"
#include "Eigen/Dense"
//#include "casadi/casadi.hpp"
#include <iostream>
#include <cmath>

//using namespace casadi;
typedef Eigen::Matrix<double, 4, 1> Vector4d;

class momentumEstimator
{
public:
    momentumEstimator(double _KI, int dim)
    {
        Eigen::MatrixXd I;
        I.resize(dim,dim);
        I.setIdentity();
        KI_=_KI*I;
        integral.resize(dim,1);
        integral.setZero();
    }
    Eigen::VectorXd estimate(Eigen::VectorXd _tau,
                             Eigen::VectorXd _CTdotq,
                             Eigen::VectorXd _g,
                             Eigen::VectorXd _p)
    {
        integral += _tau + _CTdotq + _g + r;
        r = KI_*(_p - integral);
        return r;
    }
private:
    Eigen::VectorXd r;
    Eigen::VectorXd integral;
    Eigen::MatrixXd KI_;
};

inline KDL::Frame pose_toFrame(Eigen::Matrix<double,6,1> &_pose)
{
    KDL::Frame F;
    F = KDL::Frame(KDL::Rotation::EulerZYX(_pose(5),_pose(4),_pose(3)),
                   KDL::Vector(_pose(0),_pose(1),_pose(2)));
    return F;
}

inline KDL::Vector toKDL(const Eigen::Vector3d& v)
{
    return KDL::Vector(v[0],v[1],v[2]);
}

inline KDL::Wrench toKDLWrench(const Eigen::Matrix<double,6,1>& w)
{
    return KDL::Wrench(KDL::Vector(w[0], w[1], w[2]), KDL::Vector(w[3], w[4], w[5]));
}

inline KDL::Twist toKDLTwist(const Eigen::Matrix<double,6,1>& t)
{
    return KDL::Twist(KDL::Vector(t[0], t[1], t[2]), KDL::Vector(t[3], t[4], t[5]));
}

inline KDL::Frame toKDL(const std::vector<double>& v)
{
    return KDL::Frame(KDL::Rot(KDL::Vector(v.at(3),0,0))*
                      KDL::Rot(KDL::Vector(0,v.at(4),0))*
                      KDL::Rot(KDL::Vector(0,0,v.at(5))),
                      KDL::Vector(v.at(0),v.at(1),v.at(2)));
}

inline Eigen::MatrixXd toEigen(const std::vector<Eigen::Matrix<double,3,7>>& J)
{
    Eigen::Matrix<double,12,7> Ja;
    for (int i = 0; i < J.size(); i ++)
    {
        Ja.block(i*3,0,3,7) = J.at(i);
    }
    return Ja;
}

inline Eigen::Vector3d toEigen(const KDL::Vector& v)
{
    return Eigen::Vector3d(v.x(),v.y(),v.z());
}

inline Eigen::Vector3d rotMtoEigen(const KDL::Rotation &_M)
{
    Eigen::Vector3d eul_ang;
    _M.GetEulerZYX(eul_ang(2),eul_ang(1),eul_ang(0));
    return eul_ang;
}

inline Eigen::Matrix3d toEigen(const KDL::Rotation& M)
{
    Eigen::Matrix3d E;
    for (unsigned int i = 0; i < 9; ++i)
        E(i/3, i%3) = M.data[i];
    return E;
}

inline Eigen::Matrix<double,6,1> toEigen(const KDL::Wrench& w)
{
    Eigen::Matrix<double,6,1> e;
    e << toEigen(w.force), toEigen(w.torque);
    return e;
}

inline Eigen::Matrix<double,6,1> toEigen(const KDL::Twist& t)
{
    Eigen::Matrix<double,6,1> e;
    e << toEigen(t.vel), toEigen(t.rot);
    return e;
}

inline Eigen::Matrix<double,6,1> toEigen(const KDL::Frame &_F)
{
    Eigen::Matrix<double,6,1> e;
    e << toEigen(_F.p), rotMtoEigen(_F.M);
    return e;
}

inline Eigen::VectorXd toEigen(alglib::real_1d_array& v)
{
    Eigen::Map<Eigen::VectorXd>e(v.getcontent(), v.length(), 1);
    return e;
}

inline std::vector<double> toStdVector(const Eigen::VectorXd& V)
{
    std::vector<double> v;
    v.resize(V.size());
    Eigen::VectorXd::Map(&v[0], V.size()) = V;
    return v;
}

inline Eigen::Matrix<double,6,6> spatialRotation(const KDL::Rotation& M)
{
    Eigen::Matrix<double,6,6> R = Eigen::Matrix<double,6,6>::Identity();
    R.block(0,0,3,3) = toEigen(M);
    R.block(3,3,3,3) = toEigen(M);

    return R;
}

inline Eigen::Matrix3d skew(const Eigen::Vector3d & t)
{
    Eigen::Matrix3d t_hat;

    t_hat <<     0, -t[2],  t[1],
              t[2],     0, -t[0],
             -t[1],  t[0],     0;

    return t_hat;
}

inline KDL::Jacobian adjoint(const KDL::Frame & F, const KDL::Jacobian &_J)
{
    Eigen::Matrix<double,6,6> ad;
    ad.setZero();
    ad.block(0,0,3,3) = toEigen(F.M);
    ad.block(0,3,3,3) = skew(toEigen(F.p))*toEigen(F.M);;
    ad.block(3,3,3,3) = toEigen(F.M);;

    Eigen::MatrixXd J_;
    J_.resize(6, _J.columns());
    J_ = ad*_J.data;

    KDL::Jacobian J(_J.columns());
    J.data = J_;

    return J;
}


inline KDL::Twist adjoint(const KDL::Frame & F, const KDL::Twist &T)
{
    Eigen::Matrix<double,6,6> ad;
    ad.setZero();

    Eigen::Matrix<double,6,1> t;
    t << toEigen(T.vel), toEigen(T.rot);

    ad.block(0,0,3,3) = toEigen(F.M);
    ad.block(0,3,3,3) = skew(toEigen(F.p))*toEigen(F.M);
    ad.block(3,3,3,3) = toEigen(F.M);

    Eigen::Matrix<double,6,1> t_;
    t_ = ad*t;

    KDL::Twist a(KDL::Vector(t_[0], t_[1], t_[2]), KDL::Vector(t_[3], t_[4], t_[5]));

    return a;
}

inline KDL::Wrench adjoint_force(const KDL::Frame &_F, const KDL::Wrench &_w)
{
    Eigen::Matrix<double,6,6> ad;
    ad.setZero();

    Eigen::Matrix<double,6,1> W;
    W << toEigen(_w.force), toEigen(_w.torque);

//     ad.block(0,0,3,3) = toEigen(_F.M).transpose();
//     ad.block(3,0,3,3) = -1*toEigen(_F.M).transpose()*skew(toEigen(_F.p));
//     ad.block(3,3,3,3) = toEigen(_F.M).transpose();
    
    ad.block(0,0,3,3) = toEigen(_F.M);
    ad.block(0,3,3,3) = skew(toEigen(_F.p))*toEigen(_F.M);
    ad.block(3,3,3,3) = toEigen(_F.M);
    
    Eigen::Matrix<double,6,1> W_;
    W_ = ad*W;

    KDL::Wrench Ws(KDL::Vector(W_[0], W_[1], W_[2]), KDL::Vector(W_[3], W_[4], W_[5]));

    return Ws;
}


inline Eigen::Matrix<double,6,6> adjoint(const Eigen::Vector3d & p, const Eigen::Matrix3d & R)
{
    Eigen::Matrix<double,6,6> ad;
    ad.setZero();

    ad.block(0,0,3,3) = R;
    ad.block(0,3,3,3) = skew(p)*R;
    ad.block(3,3,3,3) = R;

    return ad;
}

inline Eigen::Matrix<double,6,6> adjoint_inverse(const Eigen::Vector3d & p, const Eigen::Matrix3d &R)
{
    Eigen::Matrix<double,6,6> ad_inv;
    ad_inv.setZero();

    ad_inv.block(0,0,3,3) = R.transpose();
    ad_inv.block(0,3,3,3) = -1*R.transpose()*skew(p);
    ad_inv.block(3,3,3,3) = R.transpose();

    return ad_inv;
}

template <class MatT>
Eigen::Matrix<typename MatT::Scalar, MatT::ColsAtCompileTime, MatT::RowsAtCompileTime>
pseudoinverse(const MatT &mat, typename MatT::Scalar tolerance = typename MatT::Scalar{1e-4}) // choose appropriately
{
    typedef typename MatT::Scalar Scalar;
    auto svd = mat.jacobiSvd(Eigen::ComputeFullU | Eigen::ComputeFullV);
    const auto &singularValues = svd.singularValues();
    Eigen::Matrix<Scalar, MatT::ColsAtCompileTime, MatT::RowsAtCompileTime> singularValuesInv(mat.cols(), mat.rows());
    singularValuesInv.setZero();
    for (unsigned int i = 0; i < singularValues.size(); ++i) {
        if (singularValues(i) > tolerance)
        {
            singularValuesInv(i, i) = Scalar{1} / singularValues(i);
        }
        else
        {
            singularValuesInv(i, i) = Scalar{0};
        }
    }
    return svd.matrixV() * singularValuesInv * svd.matrixU().adjoint();
}

inline Eigen::Matrix<double,3,1> computeOrientationError(const Eigen::Matrix<double,3,3> &_R_d, 
                                                         const Eigen::Matrix<double,3,3> &_R_e)
{

    Eigen::Matrix<double,3,1> e_o;
//     e_o << 0.5*(skew(_R_e.col(0))*(_R_d.col(0)) + skew(_R_e.col(1))*(_R_d.col(1)) + skew(_R_e.col(2))*(_R_d.col(2)));
    e_o << 0.5*((_R_e.col(0).cross(_R_d.col(0))) + (_R_e.col(1).cross(_R_d.col(1))) + (_R_e.col(2).cross(_R_d.col(2))));
//    std::cout << "e_o angle/axis: " << std::endl << e_o.transpose() << std::endl;
//    Eigen::Quaterniond q_e(_R_e);
//    Eigen::Quaterniond q_d(_R_d);
//    Eigen::Quaterniond q = q_d*q_e.inverse();
//    e_o << q.x(), q.y(), q.z();
//    std::cout << "e_o quaternion: " << std::endl << e_o.transpose() << std::endl;
//    std::cout << "e_o norm: " << std::endl << e_o.norm() << std::endl;
//    std::cout << "R_d: " << std::endl << _R_d << std::endl;
//    std::cout << "R_e: " << std::endl << _R_e << std::endl;
    return e_o;
}

inline Eigen::Matrix<double, 3,1> compute_quat_err(Vector4d &_qd, Vector4d &_q)
{
    Eigen::Matrix<double, 3,1> q_err;
    double n, n_d;
    n = _q(0);
    n_d = _qd(0);
    q_err = n_d*_q.tail(3) - n*_qd.tail(3) + skew(_qd.tail(3))*_q.tail(3);
    return q_err;
}

inline Eigen::Matrix<double,3,1> computeLinearError(const Eigen::Matrix<double,3,1> &_p_d,
                                                    const Eigen::Matrix<double,3,1> &_p_e)
{
    return _p_d - _p_e;
}

inline Eigen::Matrix<double,3,1> computeOrientationVelocityError(const Eigen::Matrix<double,3,1> &_omega_d,
                                                                 const Eigen::Matrix<double,3,1> &_omega_e,
                                                                 const Eigen::Matrix<double,3,3> &_R_d,
                                                                 const Eigen::Matrix<double,3,3> &_R_e)
{
    Eigen::Matrix3d L = -0.5*(skew(_R_d.col(0))*skew(_R_e.col(0)) +
                              skew(_R_d.col(1))*skew(_R_e.col(1)) +
                              skew(_R_d.col(2))*skew(_R_e.col(2)));
    return L.inverse()*(L.transpose()*_omega_d - L*_omega_e);
}


inline void computeErrors(const KDL::Frame &_Fd,
                          const KDL::Frame &_Fe,
                          const KDL::Twist &_Vd,
                          const KDL::Twist &_Ve,
                          Eigen::Matrix<double,6,1> &e,
                          Eigen::Matrix<double,6,1> &edot)
{
//    std::cout << toEigen(_Fd.p) << std::endl;
//    std::cout << toEigen(_Fe.p) << std::endl;
//    std::cout << toEigen(_Fd.M) << std::endl;
//    std::cout << toEigen(_Fe.M) << std::endl;

    Eigen::Matrix<double,3,3,Eigen::RowMajor> R_d(_Fd.M.data);
    Eigen::Matrix<double,3,3,Eigen::RowMajor> R_e(_Fe.M.data);
    e << computeLinearError(toEigen(_Fd.p), toEigen(_Fe.p)), computeOrientationError(R_d, R_e);
    edot << computeLinearError(toEigen(_Vd.vel), toEigen(_Ve.vel)), -toEigen(_Ve.rot);//computeOrientationVelocityError(toEigen(_Vd.rot), toEigen(_Ve.rot), R_d, R_e);
}


inline Eigen::MatrixXd weightedPseudoInverse(const Eigen::MatrixXd &W,
                                             const Eigen::MatrixXd &Mat)
{
    return W.inverse()*Mat.transpose()*(Mat*W.inverse()*Mat.transpose()).inverse();
}

inline Eigen::MatrixXd rightPseudoInverse(const Eigen::MatrixXd &_Mat)
{
    return _Mat.transpose()*((_Mat*_Mat.transpose()).inverse());
}

inline Eigen::MatrixXd gradientJointLimits(const Eigen::VectorXd &q, const Eigen::MatrixXd &jntLimits, double &costValue)
{
    int n = q.size();
    costValue = 0;
    double gamma = 1.0;
    Eigen::VectorXd gradient;
    gradient.resize(n);

    for(unsigned int i = 0; i < n; i++)
    {
        if (q(i,0) < jntLimits(i,0) || q(i,0) > jntLimits(i,1))
        {
            std::cout << "joint " << i << " limits violated. Value = "<< q(i,0)*180.0/M_PI << "\n";
        }
        gradient(i,0) = 1.0/gamma * std::pow((jntLimits(i,1) - jntLimits(i,0)),2)* (2*q(i,0) - jntLimits(i,1) - jntLimits(i,0))/(std::pow((jntLimits(i,1)-q(i,0)),2)*std::pow((q(i,0)-jntLimits(i,0)),2));
        costValue = costValue + 1.0/gamma * std::pow((jntLimits(i,1) - jntLimits(i,0)),2)/((jntLimits(i,1)-q(i,0))*(q(i,0)-jntLimits(i,0)));
    }
    return gradient;
}

//Matrix ortonormalization
inline Eigen::MatrixXd matrixOrthonormalization(Eigen::MatrixXd R){

   Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(R.transpose()*R);
   Eigen::Vector3d D = es.eigenvalues();
   Eigen::Matrix3d V = es.eigenvectors();
   R = R*((1/sqrt(D(0)))*V.col(0)*V.col(0).transpose() + (1/sqrt(D(1)))*V.col(1)*V.col(1).transpose() + (1/sqrt(D(2)))*V.col(2)*V.col(2).transpose());

   return R;
}

inline double valueSign(double &_val)
{
    //std::cout<< "_val: "<<_val<<std::endl;
    double sign = 1.0;
    if (_val<0.0)
        sign = -1.0;
    else
        sign = 1.0;
    //std::cout <<"sign: "<< sign<<std::endl;
    return sign;
}

inline double invSign(double &_val)
{
    double sign = 1.0;
    if (_val<0.0)
        sign = 1.0;
    else
        sign = -1.0;

    return sign;
}

inline std::vector<unsigned int> extract_indices(const Eigen::Matrix<double,16,1>&_vec, const double &_cutoff, const char*_relOp)
{
    Eigen::Matrix<bool,16,1> result;
    std::string Op = _relOp;
    std::ptrdiff_t k=0;
    
    if(Op=="geq")
    {
        result = ((_vec.array().abs())>=_cutoff);
    }
    else if(Op=="leq")
    {
        result = ((_vec.array())<=_cutoff);
    }
    else if(Op=="ls")
    {
        result = ((_vec.array())<_cutoff);
    }
    else
    {
        result = ((_vec.array())==_cutoff);
    }

    double res2=1;
    std::vector<unsigned int>indices;
    while(res2==1)
    {
        res2 = (result.array()).maxCoeff(&k);
        result(k)=0;
        if(res2==1)
        {
            indices.push_back(k);
        }

    }
    return(indices);
}

/*inline casadi::SX eigen_to_sx(Eigen::MatrixXd &_mat)
{
    casadi::SX sx_mat = casadi::SX::zeros(_mat.rows(), _mat.cols());
    for(unsigned int i=0; i<_mat.rows(); i++)
    {
        for(unsigned int j=0; j<_mat.cols(); j++)
        {
            sx_mat(i, j) = _mat(i, j);
        }
    }
    return sx_mat;
}

inline casadi::SX eigen_to_sx(Eigen::Matrix<double, 6,6> &_mat)
{
    casadi::SX sx_mat = casadi::SX::zeros(6,6);
    for(unsigned int i=0; i<6; i++)
    {
        for(unsigned int j=0; j<6; j++)
        {
            sx_mat(i, j) = _mat(i, j);
        }
    }
    return sx_mat;
}

inline casadi::SX eigen_to_sx(Eigen::Matrix<double,6,1> &_mat)
{
    casadi::SX sx_mat = casadi::SX::zeros(_mat.rows(), _mat.cols());
    for(unsigned int i=0; i<_mat.rows(); i++)
    {
        for(unsigned int j=0; j<_mat.cols(); j++)
        {
            sx_mat(i, j) = _mat(i, j);
        }
    }
    return sx_mat;
}

inline casadi::SX eigen_to_sx(Eigen::VectorXd &_vec)
{
    casadi::SX sx_vec = casadi::SX::zeros(_vec.size(), 1);
    for(unsigned int j=0; j<_vec.size(); j++)
    {
        sx_vec(j,0) = _vec(j);
    }
    return sx_vec;
}

inline casadi::SX eigen67_to_sx(Eigen::Matrix<double,6,7> &_mat)
{
    SX sx_mat = SX::zeros(_mat.rows(),_mat.cols());
    for(unsigned int i=0; i<_mat.rows(); i++)
    {
        for(unsigned int j=0; j<_mat.cols(); j++)
        {
            sx_mat(i, j) = _mat(i, j);
        }
    }
    return sx_mat;
}

inline casadi::SX eigen76_to_sx(Eigen::Matrix<double,7,6> &_mat)
{
    SX sx_mat = SX::zeros(_mat.rows(),_mat.cols());
    for(unsigned int i=0; i<_mat.rows(); i++)
    {
        for(unsigned int j=0; j<_mat.cols(); j++)
        {
            sx_mat(i, j) = _mat(i, j);
        }
    }
    return sx_mat;
}

inline casadi::SX eigen1206_to_sx(Eigen::Matrix<double,12,6> &_mat)
{
    SX sx_mat = SX::zeros(_mat.rows(),_mat.cols());
    for(unsigned int i=0; i<_mat.rows(); i++)
    {
        for(unsigned int j=0; j<_mat.cols(); j++)
        {
            sx_mat(i, j) = _mat(i, j);
        }
    }
    return sx_mat;
}

inline casadi::SX eigen1216_to_sx(Eigen::Matrix<double,12,16> &_mat)
{
    SX sx_mat = SX::zeros(_mat.rows(),_mat.cols());
    for(unsigned int i=0; i<_mat.rows(); i++)
    {
        for(unsigned int j=0; j<_mat.cols(); j++)
        {
            sx_mat(i, j) = _mat(i, j);
        }
    }
    return sx_mat;
}

inline casadi::SX rpy_rotM_SX(casadi::SX &_r, casadi::SX &_p, casadi::SX &_y)
{    
    auto Rx = casadi::SX::eye(3);
    auto Ry = casadi::SX::eye(3);
    auto Rz = casadi::SX::eye(3);
    
    Rx(1,1) = SX::cos(_r); Rx(1,2) = -1*SX::sin(_r); 
    Rx(2,1) = SX::sin(_r); Rx(2,2) = SX::cos(_r);
    
    Ry(0,0) = SX::cos(_p); Ry(0,2) = SX::sin(_p); 
    Ry(2,0) = -1*SX::sin(_p); Ry(2,2) = SX::cos(_p);
    
    Rz(0,0) = SX::cos(_y); Rz(0,1) = -1*SX::sin(_y); 
    Rz(1,0) = SX::sin(_y); Rz(1,1) = SX::cos(_y);
    
    return mtimes(mtimes(Rz, Ry),Rx);
}

inline casadi::SX adjoint_inverse_SX(casadi::SX &_pose)
{
    SX r,p,y;
    r = _pose(3); p = _pose(4); y = _pose(5);
    auto rotM = rpy_rotM_SX(r,p,y);
    
    auto ad_sx = SX::zeros(6,6);
    ad_sx(Slice(0,3),Slice(0,3)) = rotM.T();
    ad_sx(Slice(0,3), Slice(3,6)) = mtimes(-1*rotM.T(),SX::skew(_pose(Slice(0,3))));
    ad_sx(Slice(3,6),Slice(3,6)) = rotM.T();
    
    return ad_sx;    
}

inline casadi::SX compute_ort_error_sx(SX &_eul_opt, SX &_eul_i)
{
    SX R_opt = SX::zeros(3,3);
    SX R_i = SX::zeros(3,3);
    SX r,p,y;
    
    r = _eul_opt(0); p = _eul_opt(1); y = _eul_opt(2);
    R_opt = rpy_rotM_SX(r,p,y);
    
    r = _eul_i(0); p = _eul_i(1); y = _eul_i(2);
    R_i = rpy_rotM_SX(r,p,y);
    
    SX ort_err = SX::zeros(3,1);
    ort_err = 0.5*(SX::cross(R_i(Slice(0,3), Slice(0,1)),(R_opt(Slice(0,3),Slice(0,1)))) + 
                   SX::cross(R_i(Slice(0,3), Slice(1,2)),(R_opt(Slice(0,3),Slice(1,2)))) + 
                   SX::cross(R_i(Slice(0,3), Slice(2,3)),(R_opt(Slice(0,3),Slice(2,3))))); 
    
    return ort_err;    
}*/

// Quaternion alegbra related functions

inline Vector4d quat_multiply(Vector4d &_p, Vector4d &_q)
{
    double p0q0 = _p(0)*_q(0);
    double pdot_q = _p.tail(3).dot(_q.tail(3));
//     std::cout<<"pdot_q: "<<pdot_q<<std::endl;
    Eigen::Vector3d p0q = _p(0)*_q.tail(3);
    Eigen::Vector3d q0p = _q(0)*_p.tail(3);
    Eigen::Vector3d _p3(0.0,0.0,0.0), _q3(0.0,0.0,0.0);
    _p3 = _p.tail(3); _q3 = _q.tail(3);
    Eigen::Vector3d pcross_q(0.0,0.0,0.0);
    pcross_q = _p3.cross(_q3);
    Vector4d pq(0.0,0.0,0.0,0.0);
    pq(0) = p0q0 - pdot_q;
    pq.tail(3) = p0q + q0p + pcross_q;
//     std::cout<<"pq: "<<pq.transpose()<<std::endl;
    return pq;
}

inline double quat_dot(Vector4d &_p, Vector4d &_q)
{
    double pdot_q;
    pdot_q = _p.dot(_q);
    return pdot_q;
}

inline Vector4d quat_qw(Eigen::Vector3d &_w, Vector4d &_q)
{
    Vector4d p(0.0, 0.0, 0.0, 0.0);
    p.tail(3) = _w;
//     std::cout<<"p:"<<p.transpose()<<std::endl;
//     std::cout<<"_q:"<<_q.transpose()<<std::endl;
    return quat_multiply(p, _q);
}

inline double quat_norm(Vector4d &_q)
{
    Vector4d q_star = _q;
    q_star.tail(3) = -1*q_star.tail(3);
    return std::sqrt(quat_dot(_q, _q));
}

inline Vector4d quat_conj(Vector4d &_q)
{
    Vector4d q_c;
    q_c.setZero();
    q_c = _q;
    q_c.tail(3) = -1*_q.tail(3);
    return q_c;
}

inline Vector4d quat_inv(Vector4d &_q)
{
    Vector4d q_star, q_inv;
    q_star = quat_conj(_q);
    q_inv = q_star/(std::pow(quat_norm(_q),2.0));
    return q_inv;
}

inline Vector4d mat_q_form(Vector4d &_q)
{
    Vector4d q;
    q(0) = _q(3);
    q.tail(3) = _q.tail(3);
    return q;
}

inline Eigen::Matrix<double, 2,4> get_quat(Eigen::Vector3d &_eul_ini, Eigen::Vector3d &_eul_des)
{
    Eigen::Matrix<double, 2, 4> q_mat;
    KDL::Rotation r1 = KDL::Rotation::EulerZYX(_eul_ini(2), _eul_ini(1), _eul_ini(0));
    r1.GetQuaternion(q_mat(0,1),q_mat(0,2),q_mat(0,3),q_mat(0,0));
    KDL::Rotation r2 = KDL::Rotation::EulerZYX(_eul_des(2), _eul_des(1), _eul_des(0));
    r2.GetQuaternion(q_mat(1,1),q_mat(1,2),q_mat(1,3),q_mat(1,0));
    return q_mat;
}

inline Vector4d euler_to_quat(Eigen::Vector3d &_euler)
{
    Vector4d q(0.0,0.0,0.0,0.0);
    KDL::Rotation r1 = KDL::Rotation::EulerZYX(_euler(2), _euler(1), _euler(0));
    /*KDL::Rotation r2 = KDL::Rotation::Rot(KDL::Vector(0.0,0.0,1.0),_euler(2));
    std::cout<<"r1: "<<toEigen(r1)<<std::endl;*/
    r1.GetQuaternion(q(1),q(2),q(3),q(0));
    /*std::cout<<"q: "<<q.transpose()<<std::endl;
    r2.GetQuaternion(q(1),q(2),q(3),q(0));
    std::cout<<"q(r2): "<<q.transpose()<<std::endl;*/    
    return q;
}

inline Eigen::Matrix<double,3,3> euler_to_rotMat(Eigen::Vector3d &_euler)
{
    KDL::Rotation r1 = KDL::Rotation::EulerZYX(_euler(2), _euler(1), _euler(0));
    return toEigen(r1);
}

inline Eigen::Vector3d quat_to_euler(Vector4d &_quat)
{
    Eigen::Vector3d eul_ang(0.0,0.0,0.0);
    KDL::Rotation r1 = KDL::Rotation::Quaternion(_quat(1),_quat(2),_quat(3),_quat(0));
    r1.GetEulerZYX(eul_ang(2),eul_ang(1),eul_ang(0));
    return eul_ang;
}

inline Eigen::Matrix<double,3,3> quat_to_rotM(Eigen::Vector4d &_quat)
{
    KDL::Rotation r1 = KDL::Rotation::Quaternion(_quat(1),_quat(2),_quat(3),_quat(0));
    return toEigen(r1);
}

inline Vector4d axisAng_to_quat(Eigen::Vector3d &_axis, double &_ang)
{
    Vector4d q(0.0,0.0,0.0,0.0);
    q(0) = cos(_ang/2);
    q.segment(1,3) = _axis*sin(_ang/2);
    std::cout<<"q (loc): "<<q.transpose()<<std::endl;
    return q;
}

inline Vector4d euler_to_axisAng(Eigen::Vector3d &_eul)
{
    Vector4d axisAng(0,0,0,0);
    for(unsigned int jj=0; jj<3; jj++)
    {
        if(_eul(jj)>0)
        {
            axisAng(jj) = 1.0;
            axisAng(3) = std::abs(_eul(jj));
        }
        else if(_eul(jj)<0)
        {
            axisAng(jj) = -1.0;
            axisAng(3) = std::abs(_eul(jj));
        }        
        
    }
    return axisAng;
}

inline void computer_pos_ort_errors(const Eigen::Matrix<double, 6,1> &_des_pose,
                                    const Eigen::Matrix<double, 6,1> &_des_twist,
                                    const Eigen::Matrix<double, 6,1> &_cur_pose,
                                    const Eigen::Matrix<double, 6,1> &_cur_twist,
                                    Eigen::Matrix<double, 6,1> &_pose_err,
                                    Eigen::Matrix<double, 6,1> &_twist_err)
{
    Vector4d q_des, q;
    Eigen::Vector3d eul_d, eul_i;
    eul_d = _des_pose.tail(3);
    eul_i = _cur_pose.tail(3);
    q_des = euler_to_quat(eul_d);
    q = euler_to_quat(eul_i);
    Eigen::Matrix3d Rd, Ri;
    KDL::Rotation r1 = KDL::Rotation::EulerZYX(eul_d(2), eul_d(1), eul_d(0));
    Rd = toEigen(r1);
    KDL::Rotation r2 = KDL::Rotation::EulerZYX(eul_i(2), eul_i(1), eul_i(0));
    Ri = toEigen(r2);
//     std::cout<<"eul_d: "<<eul_d.transpose()<<std::endl;
//     std::cout<<"eul_i: "<<eul_i.transpose()<<std::endl;
//     std::cout<<"ort_err(eul): "<<computeOrientationError(Rd, Ri).transpose()<<std::endl;
//     std::cout<<"ort_err(quat): "<<compute_quat_err(q_des, q).transpose()<<std::endl;
    _pose_err << computeLinearError(_des_pose.head(3),_cur_pose.head(3)), compute_quat_err(q_des, q);
    _twist_err << computeLinearError(_des_twist.head(3),_cur_twist.head(3)), computeLinearError(_des_twist.tail(3),_cur_twist.tail(3));
}

#endif
