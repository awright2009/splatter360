/** Automatic Sim(3) loop constraints for streamed, locally adjusted windows.
 * Descriptor coordinates are in the first sensor image of each window.
 * Store only compact keyframes and update the export transforms on a revisit.
 */
struct Link {
  M R=M::Identity();
  P t=P::Zero();
  double s=1;
  P operator()(const P& p) const {return t+s*R*p;}
  Link compose(const Link& b) const {return {R*b.R,(*this)(b.t),s*b.s};}
  Link inverse() const {return {R.transpose(),-R.transpose()*t/s,1/s};}
};
struct Key {
  int id;
  Link pose;
  vector<P> xyz;
  vector<std::array<uint8_t,128>> desc;
  Matrix<float,128,1> signature=Matrix<float,128,1>::Zero();
};
static vector<Key> database;
static vector<Link> corrections;
static bool loopEnabled=false;
static int closures=0,lastLoop=-100;
API void enableLoops(){loopEnabled=true;}
API int loopCount(){return closures;}

// Paired local landmark coordinates. Reject collinear triples and reflections.
using Tie=std::pair<P,P>;
static bool fitLoop(const vector<Tie>& pairs,const vector<int>& ids,Link& fit){
  P x=P::Zero(),y=P::Zero();
  for(int i:ids){x+=pairs[i].first;y+=pairs[i].second;}
  x/=ids.size(); y/=ids.size();
  M H=M::Zero();
  double d=0;
  for(int i:ids){
    P p=pairs[i].first-x;
    H+=(pairs[i].second-y)*p.transpose(); d+=p.squaredNorm();
  }
  JacobiSVD<M> svd(H,ComputeFullU|ComputeFullV);
  auto values=svd.singularValues();
  if(d<1e-7||values[1]<values[0]*.005)return false;
  M V=svd.matrixV(),U=svd.matrixU();
  if((U*V.transpose()).determinant()<0){U.col(2)*=-1;values[2]*=-1;}
  fit.R=U*V.transpose();fit.s=values.sum()/d;fit.t=y-fit.s*fit.R*x;
  return fit.s>.15&&fit.s<7&&fit.t.allFinite();
}
static bool verifyLoop(const Key& a,const Key& b,Link& fit){
  colmap::DotMatrix dots(a.desc.size(),b.desc.size());
  for(size_t i=0;i<a.desc.size();++i)for(size_t j=0;j<b.desc.size();++j){
    int sum=0;
    for(int k=0;k<128;k++)sum+=int(a.desc[i][k])*b.desc[j][k];
    dots(i,j)=sum;
  }
  colmap::FeatureMatches matches;
  colmap::FindBestMatchesBruteForce(dots,.75f,.65f,true,&matches);
  vector<Tie> pairs;
  for(auto [i,j]:matches)pairs.emplace_back(a.xyz[i],b.xyz[j]);
  if(pairs.size()<12)return false;
  auto support=[&](const Link& test){
    vector<int> ids;
    for(int i=0;i<int(pairs.size());++i){
      const auto& [x,y]=pairs[i];
      if((test(x)-y).norm()<.04*std::min(6.,y.norm()))ids.push_back(i);
    }
    return ids;
  };
  std::mt19937 rng(502);
  vector<int> best;
  for(int trial=0;trial<160;++trial){
    vector<int> sample;
    while(sample.size()<3){
      int i=rng()%pairs.size();
      if(std::find(sample.begin(),sample.end(),i)==sample.end())sample.push_back(i);
    }
    Link test;
    if(!fitLoop(pairs,sample,test))continue;
    auto ids=support(test);
    if(ids.size()>best.size())best=std::move(ids);
  }
  if(best.size()<12||best.size()*2<pairs.size()||!fitLoop(pairs,best,fit))return false;
  auto final=support(fit);
  if(final.size()<12||final.size()*2<pairs.size()||!fitLoop(pairs,final,fit))return false;
  // Require angular extent as well as a raw inlier count.
  P mean=P::Zero();
  for(int i:final)mean+=pairs[i].second.normalized();
  return (mean/final.size()).norm()<.98;
}
static bool closeLoop(const Key& now,const Key& old,const Link& local){
  Link anchor=corrections[old.id].compose(old.pose);
  Link current=corrections.back().compose(now.pose);
  Link change=anchor.compose(local).compose(current.inverse());
  Quaterniond rotation(change.R);
  P shift=change(current.t)-current.t;
  if(!shift.allFinite()||shift.norm()>12*anchor.s||change.s<.5||
     change.s>2||rotation.w()*rotation.w()<.75)return false;
  // Minimum squared incremental correction along the temporal chain, with
  // the previous visit fixed. Interpolate around the current camera center.
  for(int i=old.id+1;i<=now.id;++i){
    double u=double(i-old.id)/(now.id-old.id);
    Link delta;
    delta.R=Quaterniond::Identity().slerp(u,rotation).toRotationMatrix();
    delta.s=std::pow(change.s,u);
    delta.t=current.t+shift*u-delta.s*delta.R*current.t;
    corrections[i]=delta.compose(corrections[i]);
  }
  lastLoop=now.id;++closures;
  return true;
}
static void remember(const vector<vector<Feature>>& keys){
  int id=corrections.size();
  corrections.push_back(id?corrections.back():Link{});
  Key frame{id,{worldR,worldT,worldScale}};
  for(int face=0;face<sensors;++face){
    int used=0;
    for(const auto& key:keys[face]){
      if(used>=192/sensors)break;
      double best=1.;
      const P* found=nullptr;
      for(auto& p:faceSeeds[face]){
        double d=(pixel(p)-key.xy).squaredNorm();
        if(d<best){best=d;found=&p;}
      }
      if(!found)continue;
      P xyz=sensorRotation(face).transpose()*(*found);
      if(std::any_of(frame.xyz.begin(),frame.xyz.end(),[&](const P& x){
        return (x-xyz).norm()<.003*xyz.norm();}))continue;
      frame.xyz.push_back(xyz);
      frame.desc.emplace_back();
      for(int j=0;j<128;++j){
        frame.desc.back()[j]=uint8_t(key.desc[j]);
        frame.signature[j]+=key.desc[j];
      }
      ++used;
    }
  }
  if(frame.xyz.size()<12)return;
  frame.signature.normalize();
  if(id-lastLoop>=5){
    vector<std::pair<float,int>> scores;
    for(int j=0;j<int(database.size());++j)
      if(id-database[j].id>=8)
        scores.emplace_back(-frame.signature.dot(database[j].signature),j);
    std::sort(scores.begin(),scores.end());
    for(size_t i=0;i<std::min<size_t>(4,scores.size());++i){
      const auto& old=database[scores[i].second];
      Link fit;
      if(verifyLoop(frame,old,fit)&&closeLoop(frame,old,fit))break;
    }
  }
  // Deterministic reservoir, always retaining the first usable keyframe.
  if(database.size()<512)database.push_back(std::move(frame));
  else {
    int j=std::mt19937(id)()%id;
    if(j>0&&j<512)database[j]=std::move(frame);
  }
}
API float* loopBuffer(int count){
  if(count<1||count>65536)return nullptr;
  output.resize(count*17);
  return output.data();
}
API int correctWindow(int id){
  if(id<0||id>=int(corrections.size()))return 0;
  auto& c=corrections[id];
  for(size_t j=0;j<output.size();j+=17){
    float* a=output.data()+j;
    P p=c(P(a[0],a[1],a[2]));
    Quaterniond q=Quaterniond(c.R)*Quaterniond(a[13],a[14],a[15],a[16]);
    q.normalize();
    for(int k=0;k<3;++k){a[k]=p[k];a[10+k]+=std::log(c.s);}
    a[13]=q.w();a[14]=q.x();a[15]=q.y();a[16]=q.z();
    for(int k=0;k<17;++k)if(!std::isfinite(a[k]))return 0;
  }
  return 1;
}
