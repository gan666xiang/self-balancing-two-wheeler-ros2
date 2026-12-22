// Physical-coordinate feasible primal working-set solver; no OSQP or reference path.
#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <vector>
using Mat=Eigen::MatrixXd;using Vec=Eigen::VectorXd;using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
using Clock=std::chrono::steady_clock;
static double ms(Clock::time_point t){return std::chrono::duration<double,std::milli>(Clock::now()-t).count();}
struct Box {int n;double b,mu,L;Mat P,ff;Vec q,x,target,g,rhs;std::vector<int> mask,fi;bool valid=false;};
extern "C" void* box_create(int n,const double* data,double bound,double* setup){
 auto t=Clock::now();auto* w=new Box;w->n=n;w->b=bound;w->P=Eigen::Map<const Row>(data,n,n);
 // u' P u equals u' sym(P) u. No curvature/regularization is added.
 w->P=(.5*(w->P+w->P.transpose())).eval();Eigen::SelfAdjointEigenSolver<Mat> es(w->P,Eigen::EigenvaluesOnly);
 w->mu=es.eigenvalues()[0];w->L=es.eigenvalues()[n-1];w->valid=es.info()==Eigen::Success&&w->mu>0&&bound>0&&w->P.allFinite();
 w->q.resize(n);w->x.resize(n);w->target.resize(n);w->g.resize(n);w->rhs.resize(n);w->ff.resize(n,n);w->mask.resize(n);w->fi.reserve(n);*setup=ms(t);return w;
}
extern "C" void box_destroy(void* ptr){delete static_cast<Box*>(ptr);}
// info is deliberately compatible in field positions with historical telemetry, not OSQP status.
// own status: 1 certified, -1 invalid, -2 iteration limit, -3 time, -4 factor, -5 certificate.
extern "C" int box_solve(void* ptr,const double* qq,const double* seed,double* out,double* dual,int* active,double* info){
 auto begin=Clock::now();auto& w=*static_cast<Box*>(ptr);int n=w.n;std::fill(info,info+50,0.);w.q=Eigen::Map<const Vec>(qq,n);
 int status=-2,flags=0,hits=0,releases=0,it=0;info[31]=w.mu;info[32]=w.L;info[33]=w.L/w.mu;
 if(!w.valid||!w.q.allFinite()){info[0]=-1;return 1;}
 auto init=Clock::now();for(int i=0;i<n;i++){double z=seed?seed[i]:0.;if(!std::isfinite(z))z=0.;w.x[i]=std::clamp(z,-w.b,w.b);w.mask[i]=w.x[i]<=-w.b?-1:(w.x[i]>=w.b?1:0);}info[6]=ms(init);
 const double initial=.5*w.x.dot(w.P*w.x)+w.q.dot(w.x);auto solve=Clock::now();
 for(it=0;it<512;it++){
  // Paused experiment: preserve iteration/numerical criteria, disable wall stop for all arms.
  w.fi.clear();w.target=w.x;for(int i=0;i<n;i++)if(!w.mask[i])w.fi.push_back(i);int k=w.fi.size();
  if(k){w.ff.resize(k,k);w.rhs.resize(k);for(int i=0;i<k;i++){int ii=w.fi[i];w.rhs[i]=-w.q[ii];for(int j=0;j<n;j++)if(w.mask[j])w.rhs[i]-=w.P(ii,j)*w.x[j];for(int j=0;j<k;j++)w.ff(i,j)=w.P(ii,w.fi[j]);}
   Eigen::LLT<Mat> llt(w.ff);if(llt.info()!=Eigen::Success){status=-4;break;}Vec sol=llt.solve(w.rhs);if(!sol.allFinite()){status=-4;break;}for(int i=0;i<k;i++)w.target[w.fi[i]]=sol[i];
  }
  double alpha=1.;int hit=-1,hitSide=0;
  for(int i:w.fi){double d=w.target[i]-w.x[i];double a=1.;int side=0;if(w.target[i]>w.b){a=(w.b-w.x[i])/d;side=1;}else if(w.target[i]<-w.b){a=(-w.b-w.x[i])/d;side=-1;}
   // Deterministic first blocker, with lowest variable index for equal ratios.
   if(side&&(a<alpha||(a==alpha&&(hit<0||i<hit)))){alpha=std::max(0.,a);hit=i;hitSide=side;}
  }
  w.x+=alpha*(w.target-w.x);
  if(hit>=0){w.x[hit]=hitSide*w.b;w.mask[hit]=hitSide;hits++;continue;}
  w.g=w.P*w.x+w.q;double worst=1e-8;int release=-1;
  for(int i=0;i<n;i++){double violation=w.mask[i]==-1?-w.g[i]:(w.mask[i]==1?w.g[i]:0.);if(violation>worst){worst=violation;release=i;}}
  if(release>=0){w.mask[release]=0;releases++;continue;}
  status=1;break;
 }
 info[7]=ms(solve);info[1]=it+1;info[15]=hits;info[16]=releases;auto cert=Clock::now();w.g=w.P*w.x+w.q;
 double box=0,fr=0,sign=0,comp=0,pg=0;for(int i=0;i<n;i++){
  out[i]=w.x[i];active[i]=w.mask[i];dual[i]=w.mask[i]?-w.g[i]:0.;
  box=std::max(box,std::abs(w.x[i])-w.b);if(!w.mask[i])fr=std::max(fr,std::abs(w.g[i]));else {sign=std::max(sign,w.mask[i]==-1?-w.g[i]:w.g[i]);comp=std::max(comp,std::abs(dual[i]*(w.mask[i]==-1?w.x[i]+w.b:w.b-w.x[i])));}
  double projection=std::clamp(w.x[i]-w.g[i]/w.L,-w.b,w.b);pg=std::max(pg,std::abs(w.L*(w.x[i]-projection)));
 }
 double scale=w.mu*std::max(1.,w.x.lpNorm<Eigen::Infinity>()),eta=pg/scale;double final=.5*w.x.dot(w.P*w.x)+w.q.dot(w.x);double increase=(final-initial)/std::max(1.,std::abs(initial));
 if(box>1e-8)flags|=4;if(eta>1e-7||std::max(fr,sign)/scale>1e-7)flags|=8;if(comp>1e-8)flags|=16;if(increase>1e-12)flags|=32;if(status!=1)flags|=64;if(!w.x.allFinite())flags|=1;
 if(flags&&status==1)status=-5;
 info[0]=status;info[19]=fr;info[20]=sign;info[21]=comp;info[22]=box;info[23]=eta;info[24]=pg;info[25]=initial;info[26]=final;info[27]=increase;info[28]=(w.g+Eigen::Map<Vec>(dual,n)).lpNorm<Eigen::Infinity>();info[29]=std::max(fr,sign)/scale;info[10]=ms(cert);info[13]=ms(begin);info[14]=flags;
 return flags;
}
