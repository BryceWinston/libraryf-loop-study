struct AttitudeInterval {
    Quatd previous = Quatd::Identity();
    double stamp = -1.;
    double quiet_until=-1., restarting_until=-1.;
    Mat3d basis=Mat3d::Identity();
    bool Restart(double t,double previous_t,const resume_scan::Tracker& history,bool aided) {
        // No route origin or velocity direction is assumed. Successive
        // near-coincident poses provide a short stationary reference. Velocity
        // extrapolation on its own is unreliable as the platform starts again.
        if(t<=previous_t)quiet_until=restarting_until=-1.;
        const auto& h=history.recent;
        if(h.size()>=4 && previous_t>=h.back().stamp &&
           previous_t-h.back().stamp<.42 && h.back().stamp-h.front().stamp>.50 &&
           history.Speed().norm()<.24){
            bool quiet=true;
            for(const auto& x:h)if((x.p-h.back().p).norm()>.23)quiet=false;
            if(quiet)quiet_until=previous_t+1.6;
        }
        if(aided && (previous_t<quiet_until || previous_t<restarting_until))
            restarting_until=t+1.3;
        return t<restarting_until;
    }
    double reference_time=-1., release_time=-1.;
    IMUPtr last;
    int samples = 0, moving = 0;
    bool has_end = false;
    // Keep only relative yaw over a short packet interruption. Avoid treating
    // a slowly drifting heading as an independent absolute measurement.
    bool TemporaryReference(double now,double prior_time,const Quatd& at_prior,
               const Mat3d& entered,bool fresh,Mat3d& estimate) {
        if(!has_end || std::abs(now-stamp)>.0001 || samples<60 || moving<10) {
            release_time=-1.;return false;
        }
        if(fresh) {
            if(now>=release_time || now-reference_time>3.8) {
                reference_time=prior_time;
                basis=entered*at_prior.conjugate().toRotationMatrix();
            }
            release_time=now+1.25;
        }
        if(now>=release_time || (!fresh&&now-reference_time>4.))return false;
        estimate=basis*previous.toRotationMatrix();
        return estimate.allFinite();
    }

    static bool Valid(const IMUPtr& x) {
        return x && std::isfinite(x->timestamp) && x->angular_velocity.allFinite() &&
               x->attitude.coeffs().allFinite() && std::abs(x->attitude.squaredNorm()-1.) < 1.e-4;
    }
    void Clear() {
        quiet_until=restarting_until=-1.;
        release_time=-1.;
        samples=0;
        moving=0;
        has_end=false;
        last.reset();
    }
    // Reject abrupt changes of the reported reference frame when the two
    // angular-rate samples bracketing a short gap cannot support that change.
    // Endpoint rates do not identify the motion over a long interval.
    static bool Consistent(const IMUPtr& a,const IMUPtr& b) {
        const double dt=b->timestamp-a->timestamp;
        if(!(dt>0.))return false;
        if(dt>.50)return true;
        const Vec3d v=.5*dt*(a->angular_velocity+b->angular_velocity);
        const double span=v.norm();
        if(!std::isfinite(span))return false;
        const Quatd guess=span>1.e-8 ? Quatd(Eigen::AngleAxisd(span,v/span)) : Quatd::Identity();
        const Quatd observed=a->attitude.conjugate()*b->attitude;
        const double error=guess.angularDistance(observed);
        return error<.09+2.1*dt*dt;
    }
    // Require repeated agreement on intact adjacent measurements, including
    // non-stationary intervals. A stream of constant identity quaternions
    // cannot switch this option on. Quaternion sign flips have no effect.
    bool Update(const MeasureGroup &m,const IMUPtr& upper,Mat3d& increment,double& missing) {
        missing=0.;
        const double t=m.lidar_end_time_;
        if(!std::isfinite(t) || (has_end&&t<=stamp)){ Clear();return false; }
        if(m.imu_.empty())return false;
        for(const auto& u:m.imu_){
            if(!Valid(u)){ Clear();continue; }
            if(last) {
                const double dt=u->timestamp-last->timestamp;
                if(dt<=0. || dt>8.) {
                    Clear();
                } else if(dt<=.03) {
                    const Vec3d predicted=.5*dt*(last->angular_velocity+u->angular_velocity);
                    const Eigen::AngleAxisd diff(last->attitude.conjugate()*u->attitude);
                    const Vec3d observed=diff.angle()*diff.axis();
                    const double err=(predicted-observed).norm();
                    if(!std::isfinite(err)||err>.018+.28*predicted.norm()) {
                        Clear();
                    } else {
                        samples=std::min(600,samples+1);
                        if(std::abs(predicted.z())>6.e-5) {
                            const double scale=observed.z()/predicted.z();
                            if(scale>.45 && scale<1.65)moving=std::min(200,moving+1);
                            else if(std::abs(predicted.z())>.0006)moving=std::max(0,moving-4);
                        }
                    }
                } else {
                    if(!Consistent(last,u))Clear();
                    else missing=std::max(missing,dt);
                }
            }
            last=u;
        }
        if(!Valid(last)||last!=m.imu_.back()){Clear();return false;}
        const double dt=t-stamp;
        const double wait=t-last->timestamp;
        Quatd next=last->attitude;
        bool ok=wait>=-1.e-4 && wait<.014;
        if(Valid(upper)&&upper->timestamp>t && wait>0.){
            const double span=upper->timestamp-last->timestamp;
            if(span<7.5 && Consistent(last,upper)){
                next=last->attitude.slerp(wait/span,upper->attitude);
                ok=true;
                if(wait>.05)missing=std::max(missing,span);
            }
        }
        if(!ok){has_end=false;return false;}
        const Quatd delta=previous.conjugate()*next;
        const double turn=Eigen::AngleAxisd(delta).angle();
        const bool trust=has_end && samples>=60 && moving>=10 && dt>.02 && dt<7.5 &&
             missing>=.12 && turn<std::min(3.12,.20+4.6*dt) && delta.coeffs().allFinite();
        previous=next; stamp=t; has_end=true;
        if(trust)increment=delta.toRotationMatrix();
        return trust;
    }
};

// If a driver does not publish an orientation, estimate ONLY short missing
// spans by integrating the two available angular-rate endpoints. For long
// unobserved spans, endpoint angular rates can be entirely misleading.
struct ShortRateInterval {
    IMUPtr left;
    double when=-1.;
    void Clear(){left.reset();when=-1.;}
    bool Update(const MeasureGroup& m,const IMUPtr& upper,const Vec3d& bias,Mat3d& inc,double &widest){
        if(m.imu_.empty())return false;
        if(AttitudeInterval::Valid(m.imu_.back())){Clear();return false;}
        auto prior=left;const double begin=when,end=m.lidar_end_time_;
        left=m.imu_.back();when=end;
        if(!prior||!left||!(end>begin+.005&&begin>0.&&end<begin+1.6)||
           !bias.allFinite()||bias.norm()>.5)return false;
        inc.setIdentity();widest=0.;
        double used=0.;
        auto segment=[&](const IMUPtr& current){
            if(!current||!prior)return false;
            const double a=prior->timestamp,b=current->timestamp,span=b-a;
            const double lo=std::max(a,begin),hi=std::min(b,end);
            if(!std::isfinite(a)||!std::isfinite(b)||span<0.)return false;
            if(hi<=lo){prior=current;return true;}
            if(span>.46)return false;
            if(!current->angular_velocity.allFinite()||!prior->angular_velocity.allFinite()||
                std::max(current->angular_velocity.norm(),prior->angular_velocity.norm())>7.)return false;
            const double fraction=(.5*(lo+hi)-a)/span;
            const Vec3d omega=(1.-fraction)*prior->angular_velocity+
                                fraction*current->angular_velocity-bias;
            inc=inc*SO3::exp((hi-lo)*omega).matrix();
            widest=std::max(widest,span);used+=hi-lo;prior=current;return true;
        };
        for(const auto& x:m.imu_)if(!segment(x))return false;
        if(prior && prior->timestamp<end && !segment(upper))return false;
        return std::abs(end-begin-used)<.001 && widest>=.12 && inc.allFinite();
    }
};

