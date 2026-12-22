#ifndef BALANCE_ASSIST_PHYSICAL_CERTIFICATE_HPP
#define BALANCE_ASSIST_PHYSICAL_CERTIFICATE_HPP
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
namespace balance_assist_controller {
struct PhysicalCertificate {
 double box=std::numeric_limits<double>::infinity();
 double eta=std::numeric_limits<double>::infinity();
 double free_normalized=std::numeric_limits<double>::infinity();
 double sign_normalized=std::numeric_limits<double>::infinity();
 double complementarity=std::numeric_limits<double>::infinity();
 double objective=std::numeric_limits<double>::infinity();
 double mu=0.,L=0.; bool valid=false;
};
// Physical coordinates. Call/timer must include this eigendecomposition.
// The feasible zero seed has F(0)=0 for this objective (no omitted constant).
inline PhysicalCertificate certify_box(const Eigen::MatrixXd& P,
 const Eigen::VectorXd& q,const Eigen::VectorXd& U,double bound) {
 PhysicalCertificate c;
 if(P.rows()<1||P.rows()!=P.cols()||P.rows()!=q.size()||q.size()!=U.size()||
    !P.allFinite()||!q.allFinite()||!U.allFinite()||!std::isfinite(bound)||bound<=0.)return c;
 Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(P,Eigen::EigenvaluesOnly);
 if(es.info()!=Eigen::Success)return c;
 c.mu=es.eigenvalues()[0];c.L=es.eigenvalues()[P.rows()-1];
 if(!(c.mu>0.)||!std::isfinite(c.L))return c;
 const Eigen::VectorXd g=P*U+q;const double scale=c.mu*std::max(1.,U.lpNorm<Eigen::Infinity>());
 double pg=0.,fr=0.,wrong=0.;c.box=0.;c.complementarity=0.;
 for(Eigen::Index i=0;i<U.size();++i){
  c.box=std::max(c.box,std::abs(U[i])-bound);
  const bool lower=std::abs(U[i]+bound)<=1e-8;
  const bool upper=std::abs(U[i]-bound)<=1e-8;
  if(lower){wrong=std::max(wrong,-g[i]);c.complementarity=std::max(c.complementarity,std::abs(g[i]*(U[i]+bound)));}
  else if(upper){wrong=std::max(wrong,g[i]);c.complementarity=std::max(c.complementarity,std::abs(g[i]*(bound-U[i])));}
  else fr=std::max(fr,std::abs(g[i]));
  const double proj=std::clamp(U[i]-g[i]/c.L,-bound,bound);
  pg=std::max(pg,std::abs(c.L*(U[i]-proj)));
 }
 c.eta=pg/scale;c.free_normalized=fr/scale;c.sign_normalized=wrong/scale;
 c.objective=.5*U.dot(P*U)+q.dot(U);
 const double feasible_zero_objective=0.;
 c.valid=c.box<=1e-8&&c.eta<=1e-7&&c.free_normalized<=1e-7&&c.sign_normalized<=1e-7&&c.complementarity<=1e-8&&
  std::isfinite(c.objective)&&c.objective-feasible_zero_objective<=1e-12*std::max(1.,std::abs(feasible_zero_objective));
 return c;
}
}
#endif
