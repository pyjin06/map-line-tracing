/* Only the estimator. Its boundary contains encoder counts, IR and applied/requested PWM. */
#define LOC43_BUILD
#include "native.h"
#include "encoder34.h"
#include <math.h>
#include <string.h>

#define PI43 3.14159265358979323846f
#define TAU43 (2.f*PI43)
#define MAX43 128

typedef struct { float x, y, h, k; } Center43;
typedef struct { float s, e, h, w, drift; } Particle43;
typedef struct {
    const Map43 *map;
    Config43 cfg;
    Encoder34 encoder;
    Calibration34 meter;
    Fix43 fix;
    Particle43 pose;
    int64_t last_l, last_r;
    float dead_x, dead_y, dead_h, dead_s, yaw, v, odom, budget;
    uint32_t rng, tick, last, in_count, samples[4], clear_since, mark_at;
    uint16_t bad, consecutive, last_side;
    int started, inconsistent;
    Particle43 bank[];
} Local43;

static float bound43(float x,float lo,float hi) { return fminf(hi,fmaxf(lo,x)); }
static float square43(float x) { return x*x; }
static float rad43(float h) { return h>PI43 ? h-TAU43 : h< -PI43 ? h+TAU43 : h; }
static float cycle43(float s,float n) {
    while (s<0) s+=n;
    while (s>=n) s-=n;
    return s;
}

static Center43 center43(const Map43 *m,float s) {
    float index=cycle43(s,m->length)/m->step;
    int i=(int)index;
    if (i>=m->nodes) i=m->nodes-1;
    const Node43 *a=&m->line[i], *b=&m->line[i+1==m->nodes?0:i+1];
    float t=bound43(index-i,0.f,1.f);
    return (Center43){.1f*(a->x10+t*(b->x10-a->x10)),.1f*(a->y10+t*(b->y10-a->y10)),
        rad43(.0001f*a->h10000+t*rad43(.0001f*(b->h10000-a->h10000))),
        .00001f*(a->k100000+t*(b->k100000-a->k100000))};
}

static void xy43(const Map43 *m,Particle43 p,float *x,float *y) {
    Center43 c=center43(m,p.s);
    *x=c.x-p.e*sinf(c.h);
    *y=c.y+p.e*cosf(c.h);
}

/* Constrain progression to the connected local path. A nearby parallel tape
   cannot silently move a hypothesis to a different part of the lap. */
static Particle43 project43(const Map43 *m,float prediction,float x,float y,float heading) {
    float s=prediction;
    for (int j=0;j<2;++j) {
        Center43 c=center43(m,s);
        float along=cosf(c.h)*(x-c.x)+sinf(c.h)*(y-c.y);
        s=bound43(s+along,prediction-19.f,prediction+19.f);
    }
    Center43 c=center43(m,s);
    float e=-sinf(c.h)*(x-c.x)+cosf(c.h)*(y-c.y);
    return (Particle43){s,e,heading,1.f,0.f};
}

static void advance43(const Map43 *m,Particle43 *p,float distance,float turn) {
    Center43 c=center43(m,p->s);
    float mid=rad43(p->h+.5f*turn-c.h);
    float factor=bound43(1.f-c.k*p->e,.56f,1.44f);
    p->s+=distance*cosf(mid)/factor;
    p->e=bound43(p->e+distance*sinf(mid),-210.f,210.f);
    p->h=rad43(p->h+turn);
}

static uint32_t next43(Local43 *s) {
    uint32_t x=s->rng;
    x^=x<<13; x^=x>>17; x^=x<<5;
    s->rng=x;
    ++s->fix.draws;
    return x;
}

static float uniform43(Local43 *s) { return (next43(s)>>8)*(1.f/16777216.f); }
static float noise43(Local43 *s) { return (uniform43(s)+uniform43(s)-1.f)*2.45f; }

static int hit43(Local43 *s,float x,float y) {
    ++s->fix.probes;
    if (!(x>=-.5f && x<s->map->width-.5f && y>=-.5f && y<s->map->height-.5f)) return 0;
    unsigned ix=(unsigned)(x+.5f), iy=(unsigned)(y+.5f);
    const Map43 *m=s->map;
    for (unsigned j=m->rows[iy];j<m->rows[iy+1];j+=2) {
        if (ix<m->runs[j]) break;
        if (ix<m->runs[j+1]) return 1;
    }
    return 0;
}

/* Bernoulli tape likelihood from five footprint samples, with nonzero outlier
   probability. The compressed path-only model uses an analytic tape boundary. */
static void optics43(Local43 *s,Particle43 p,float pred[4]) {
    Center43 c=center43(s->map,p.s);
    float slide=s->cfg.front/s->cfg.mpp, pitch=s->cfg.pitch/s->cfg.mpp, radius=s->cfg.radius/s->cfg.mpp;
    float co=cosf(p.h), si=sinf(p.h);
    float x=c.x-p.e*sinf(c.h)+slide*co, y=c.y+p.e*cosf(c.h)+slide*si;
    Center43 near={0};
    if (s->cfg.compact) near=center43(s->map,p.s+slide*cosf(rad43(p.h-c.h)));
    static const float vote[6]={.045f,.105f,.29f,.72f,.90f,.955f};
    for (int i=0;i<4;++i) {
        float offset=(i-1.5f)*pitch, px=x-offset*si, py=y+offset*co;
        if (s->cfg.compact) {
            float cross=-sinf(near.h)*(px-near.x)+cosf(near.h)*(py-near.y);
            pred[i]=bound43(.5f+(s->map->tape_width*.5f-fabsf(cross))/(2.5f*radius+2.f),.06f,.94f);
        } else {
            int v=hit43(s,px,py)+hit43(s,px+radius,py)+hit43(s,px-radius,py)+hit43(s,px,py+radius)+hit43(s,px,py-radius);
            pred[i]=vote[v];
        }
    }
}

static float likelihood43(Local43 *s,Particle43 p,const float obs[4],float *mismatch) {
    float pred[4], prob=1.f, error=0.f;
    optics43(s,p,pred);
    for (int i=0;i<4;++i) {
        prob*=obs[i]*pred[i]+(1.f-obs[i])*(1.f-pred[i]);
        error+=fabsf(obs[i]-pred[i]);
    }
    *mismatch=.25f*error;
    return .028f+.972f*prob;
}

static int side43(unsigned raw) {
    return raw==1 || raw==3 ? 1 : raw==8 || raw==12 ? -1 : 0;
}

static float landmark43(Local43 *s,Particle43 p,int side) {
    float phase=cycle43(p.s+s->cfg.front/s->cfg.mpp,s->map->length), dist=210.f;
    for (int j=0;j<s->map->marks;++j) if (s->map->directions[j]==side) {
        float d=fabsf(phase-s->map->landmarks[j]);
        dist=fminf(dist,fminf(d,s->map->length-d));
    }
    return 1.f+.42f*fmaxf(0.f,1.f-dist/104.f);
}

static Particle43 local_update43(Local43 *s,Particle43 base,const float obs[4],unsigned raw,int sigma) {
    static const int delta[13][3]={
        {0,0,0},{-1,0,0},{1,0,0},{0,-1,0},{0,1,0},{0,0,-1},{0,0,1},
        {0,-1,-1},{0,-1,1},{0,1,-1},{0,1,1},{-1,1,0},{1,-1,0}};
    float sx=bound43(s->fix.sigma_s*.56f,6.f,24.f);
    float ex=bound43(s->fix.sigma_e*.60f,3.f,17.f);
    float hx=bound43(s->fix.sigma_h*.62f,.04f,.27f);
    float best=0.f, total=0.f, m[3]={0}, q[3]={0};
    float prior[3]={s->fix.sigma_s,s->fix.sigma_e,s->fix.sigma_h};
    Particle43 result=base;
    for (int i=0;i<13;++i) {
        if ((raw==6 || !raw) && delta[i][0]) continue;
        Particle43 p=base;
        p.s+=sx*delta[i][0]; p.e+=ex*delta[i][1]; p.h=rad43(p.h+hx*delta[i][2]);
        float mismatch;
        float w=likelihood43(s,p,obs,&mismatch)*(i==0 ? 1.6f : i<7 ? 1.f : .55f);
        if (w>best) { best=w; result=p; }
        if (sigma) {
            float d[3]={p.s-base.s,p.e-base.e,rad43(p.h-base.h)};
            for (int j=0;j<3;++j) { m[j]+=w*d[j]; q[j]+=w*d[j]*d[j]; }
            total+=w;
        }
    }
    if (!sigma) return result;
    for (int j=0;j<3;++j) m[j]/=total;
    /* Bernoulli candidate moments; the along-track marginal is unconstrained
       by a stable central or blank pattern. Floors retain model uncertainty. */
    if (raw!=6 && raw) s->fix.sigma_s=fmaxf(s->budget,.94f*prior[0]+.06f*sqrtf(fmaxf(0.f,q[0]/total-m[0]*m[0])));
    s->fix.sigma_e=fmaxf(6.f,.9f*prior[1]+.1f*sqrtf(fmaxf(0.f,q[1]/total-m[1]*m[1])));
    s->fix.sigma_h=fmaxf(.10f,.92f*prior[2]+.08f*sqrtf(fmaxf(0.f,q[2]/total-m[2]*m[2])));
    result=base;
    result.s+=.62f*m[0]; result.e+=.75f*m[1]; result.h=rad43(result.h+.75f*m[2]);
    return result;
}

static void resample43(Local43 *s,Particle43 *p,int n) {
    Particle43 *dst=p+n;
    float initial=uniform43(s)/n, cumulative=p[0].w;
    for (int k=0,j=0;k<n;++k) {
        float needle=initial+(float)k/n;
        while (needle>cumulative && j<n-1) cumulative+=p[++j].w;
        dst[k]=p[j];
        dst[k].w=1.f/n;
        dst[k].s+=noise43(s)*2.3f;
        dst[k].e+=noise43(s)*2.3f;
        dst[k].h=rad43(dst[k].h+noise43(s)*.022f);
    }
    memcpy(p,dst,(size_t)n*sizeof(*p));
    s->fix.flags|=L43_RESAMPLED;
    ++s->fix.resamples;
}

static Particle43 ensemble43(Local43 *s,const float obs[4],unsigned raw,float travel,float turn,int observe,int mark) {
    int n=s->cfg.count;
    Particle43 *p=s->bank;
    float total=0.f, best=-1.f;
    int mode=0, is_route=s->cfg.method==L43_ROUTE;
    for (int i=0;i<n;++i) {
        advance43(s->map,&p[i],travel*(1.f+p[i].drift),turn*(1.f-.38f*p[i].drift));
        if (!is_route) {
            p[i].s+=noise43(s)*(.48f+.16f*fabsf(travel));
            p[i].e=bound43(p[i].e+noise43(s)*(.53f+.26f*fabsf(travel)),-210,210);
            p[i].h=rad43(p[i].h+noise43(s)*(.014f+.15f*fabsf(turn)));
        }
        float err;
        float l=observe?likelihood43(s,p[i],obs,&err):1.f;
        if (observe && is_route) {
            /* Keep s/drift alternatives. A cheap local lateral/heading search
               accompanies each option while continuous center carries little phase evidence. */
            for (int k=-1;k<=1;k+=2) {
                Particle43 candidate=p[i];
                candidate.e+=5.f*k;
                candidate.h=rad43(candidate.h+.047f*k);
                float v=.87f*likelihood43(s,candidate,obs,&err);
                if (v>l) { l=v; p[i]=candidate; }
            }
        }
        if (mark) l*=landmark43(s,p[i],mark);
        if (raw==6 || !raw) l=.78f+.22f*l;
        p[i].w=(.996f*p[i].w+.004f/n)*l;
        total+=p[i].w;
        if (p[i].w>best) { best=p[i].w; mode=i; }
    }
    float ss=0.f, ee=0.f, hh=0.f, sum2=0.f, mass=0.f, lo=p[mode].s, hi=lo;
    float alternative=0.f, mean_s=0.f;
    Particle43 anchor=p[mode];
    for (int i=0;i<n;++i) {
        float w=(p[i].w/=total);
        sum2+=w*w;
        mean_s+=w*p[i].s;
        float ds=fabsf(p[i].s-anchor.s), dh=fabsf(rad43(p[i].h-anchor.h));
        if (ds<=52.f && fabsf(p[i].e-anchor.e)<=31.f && dh<=.42f) {
            mass+=w;
            ss+=w*p[i].s; ee+=w*p[i].e; hh+=w*rad43(p[i].h-anchor.h);
        } else if (ds>90.f || dh>.6f) alternative+=w;
        if (w>=.10f/n) { lo=fminf(lo,p[i].s); hi=fmaxf(hi,p[i].s); }
    }
    Particle43 result={ss/mass,ee/mass,rad43(anchor.h+hh/mass),1.f,0.f};
    float ks=0.f,ke=0.f,kh=0.f;
    for (int i=0;i<n;++i) {
        ks+=p[i].w*square43(p[i].s-mean_s);
        ke+=p[i].w*square43(p[i].e-result.e);
        kh+=p[i].w*square43(rad43(p[i].h-result.h));
    }
    s->fix.sigma_s=fmaxf(s->budget,sqrtf(ks));
    s->fix.sigma_e=fmaxf(6.f,sqrtf(ke));
    s->fix.sigma_h=fmaxf(.10f,sqrtf(kh));
    s->fix.ess=1.f/sum2;
    s->fix.confidence=mass;
    s->fix.alternative=alternative;
    s->fix.lower=lo; s->fix.upper=hi;
    if (!is_route && observe && raw!=6 && raw && s->fix.ess<.57f*n) resample43(s,p,n);
    return result;
}

size_t loc43_bytes(unsigned count) {
    return count<=MAX43 ? sizeof(Local43)+2U*count*sizeof(Particle43) : 0;
}

int loc43_init(void *memory,const Map43 *map,const Config43 *cfg,const int32_t *meter) {
    if (cfg->method<0 || cfg->method>L43_ROUTE || cfg->period<4 || cfg->period>32 || !(cfg->mpp>0.f) ||
        cfg->count<0 || cfg->count>MAX43 || (cfg->method>=L43_PARTICLE && cfg->count<4)) return 0;
    Local43 *s=memory;
    memset(s,0,loc43_bytes((unsigned)cfg->count));
    s->cfg=*cfg; s->map=map; s->rng=cfg->seed ? cfg->seed : 1;
    if (meter && !calibrate34(&s->meter,meter)) return 0;
    s->dead_s=cfg->initial_s;
    Center43 c=center43(map,s->dead_s);
    s->dead_h=rad43(c.h+cfg->initial_h);
    s->pose=(Particle43){s->dead_s,cfg->initial_e,s->dead_h,1.f,0.f};
    xy43(map,s->pose,&s->dead_x,&s->dead_y);
    s->fix.sigma_s=s->budget=cfg->prior_s;
    s->fix.sigma_e=13.f; s->fix.sigma_h=.19f;
    for (int i=0;i<cfg->count;++i) {
        Particle43 p=s->pose;
        float row=(2.f*i+1)/cfg->count-1.f;
        p.s+=cfg->method==L43_ROUTE ? 1.65f*row*cfg->prior_s : cfg->prior_s*noise43(s);
        p.e+=8.f*noise43(s);
        p.h=rad43(p.h+.14f*noise43(s));
        p.w=1.f/cfg->count;
        p.drift=.115f*(cfg->method==L43_ROUTE ? row : noise43(s));
        if (cfg->seed_phase && i>=3*cfg->count/4) p.s+=cfg->seed_phase;
        s->bank[i]=p;
    }
    return 1;
}

int loc43_step(void *memory,const Frame43 *f,Fix43 *out) {
    Local43 *s=memory;
    if (!s->started) {
        s->started=1; s->last=f->ms; s->clear_since=f->ms;
        encoder_reset34(&s->encoder,f->counters,f->ms);
        return 0;
    }
    encoder_read34(&s->encoder,&s->meter,f->counters,f->ms,f->pwm_left,f->pwm_right);
    for (int i=0;i<4;++i) s->samples[i]+=!!(f->ir&(8U>>i));
    ++s->in_count;
    unsigned elapsed=f->ms-s->last;
    if (elapsed<(unsigned)s->cfg.period) return 0;
    float dt=.001f*elapsed;
    s->last=f->ms;
    bool calibrated=calibrated34(&s->meter), healthy=calibrated&&trusted34(&s->encoder);
    bool wheel_valid=calibrated&&s->encoder.reason<=ENC34_WARMUP&&elapsed<=96U;
    Fix43 *v=&s->fix;
    v->flags=healthy ? 0 : L43_ENCODER;
    if (!healthy) s->clear_since=f->ms;
    float dl=.000001f*(float)(s->encoder.left_um-s->last_l), dr=.000001f*(float)(s->encoder.right_um-s->last_r);
    s->last_l=s->encoder.left_um; s->last_r=s->encoder.right_um;
    float travel=(dl+dr)*.5f;
    s->odom+=travel/s->cfg.mpp;
    float instant=wheel_valid ? travel/dt : 0.f;
    s->v+=(instant-s->v)*bound43(dt/(dt+.027f),0.f,1.f);
    float raw_diff=wheel_valid ? (dl-dr)/dt : 0.f;
    float turn=raw_diff/s->cfg.track_width;
    if (s->cfg.method!=L43_DR) {
        float slip=1.f-s->cfg.slip*bound43(fabsf(s->v)/.95f,0.f,1.f);
        turn*=s->cfg.turn_eff*slip;
        float gain=dt/(s->cfg.yaw_tau+dt);
        s->yaw+=(turn-s->yaw)*gain;
    } else s->yaw=turn;
    v->yaw=s->yaw; v->v=s->v;
    v->diff=.001f*yaw34(&s->encoder);
    v->left=.0005f*(s->encoder.speed[0]+s->encoder.speed[2]);
    v->right=.0005f*(s->encoder.speed[1]+s->encoder.speed[3]);
    if (!wheel_valid) travel=.4f*s->v*dt;
    float d=travel/s->cfg.mpp, dh=s->yaw*dt;
    float drift=fabsf(d)*.015f+fabsf(dh)*1.8f+(wheel_valid?.045f:dt*72.f);
    s->budget=bound43(s->budget+drift,7.f,550.f);
    v->sigma_s=bound43(fmaxf(v->sigma_s,s->budget),7.f,650.f);
    v->sigma_e=bound43(v->sigma_e+fabsf(d)*.027f+fabsf(dh)*1.8f+(wheel_valid?0.f:dt*54.f),6.f,180.f);
    v->sigma_h=bound43(v->sigma_h+.0012f+fabsf(dh)*.018f+(wheel_valid?0.f:dt*.50f),.10f,1.6f);
    float obs[4];
    for (int i=0;i<4;++i) {
        float last=!!(f->ir&(8U>>i));
        obs[i]=s->cfg.history ? .68f*last+.32f*(float)s->samples[i]/s->in_count : last;
        s->samples[i]=0;
    }
    s->in_count=0;
    int side=side43(f->ir), mark=0;
    int same=side && side==(int)s->last_side-1;
    s->consecutive=same ? (uint16_t)(s->consecutive+1U) : (uint16_t)(side!=0);
    s->last_side=(uint16_t)(side+1);
    if (s->cfg.landmarks && healthy && s->consecutive>=2 && side*s->yaw>.76f && f->ms-s->mark_at>165U) {
        mark=side; s->mark_at=f->ms; ++v->landmarks; v->flags|=L43_LANDMARK;
    }
    int observes=s->cfg.method>=L43_MATCH && f->ir!=15;
    float prev=s->pose.s;
    if (s->cfg.method>=L43_PARTICLE) {
        s->pose=ensemble43(s,obs,f->ir,d,dh,observes,mark);
        if (v->alternative>.22f || v->confidence<.62f) v->flags|=L43_AMBIGUOUS;
    } else {
        if (!observes && s->cfg.method<=L43_DAMPED) {
            s->dead_x+=d*cosf(s->dead_h+.5f*dh);
            s->dead_y+=d*sinf(s->dead_h+.5f*dh);
            s->dead_h=rad43(s->dead_h+dh);
            /* Odometry position stays unconstrained even after loss of the track. */
            s->pose=project43(s->map,s->dead_s+d,s->dead_x,s->dead_y,s->dead_h);
            s->dead_s=s->pose.s;
        } else {
            advance43(s->map,&s->pose,d,dh);
            if (observes) s->pose=local_update43(s,s->pose,obs,f->ir,s->cfg.method==L43_SIGMA);
        }
        v->confidence=1.f; v->ess=1.f; v->alternative=0.f;
        v->lower=v->upper=s->pose.s;
    }
    float likelihood=likelihood43(s,s->pose,obs,&v->mismatch);
    if (f->ir!=15 && (v->mismatch>s->cfg.miss_limit || likelihood<.053f)) s->bad=(uint16_t)fminf(50.f,s->bad+1.f);
    else if (s->bad) --s->bad;
    if (s->bad>=3) v->flags|=L43_MISMATCH;
    if (fabsf(s->pose.s-prev)>fabsf(d)+36.f) {
        v->flags|=L43_JUMP;
        s->inconsistent=7;
    }
    if (s->inconsistent) { --s->inconsistent; v->flags|=L43_JUMP; }
    if (fabsf(s->pose.e)>44.f || f->ir==0) v->flags|=L43_OFF;
    if (fabsf(rad43(s->pose.h-center43(s->map,s->pose.s).h))>1.15f) v->flags|=L43_ORDER;
    if (!v->flags || !(v->flags&(L43_ENCODER|L43_AMBIGUOUS|L43_MISMATCH|L43_JUMP|L43_OFF|L43_ORDER)))
        if (f->ms-s->clear_since>=48U) v->flags|=L43_OK;
    v->s=s->pose.s; v->e=s->pose.e; v->h=s->pose.h; v->ms=f->ms; v->odo_s=s->odom+s->cfg.initial_s;
    if (s->cfg.method<=L43_DAMPED) { v->x=s->dead_x; v->y=s->dead_y; }
    else xy43(s->map,s->pose,&v->x,&v->y);
    v->lower=fminf(v->lower,v->s-1.96f*v->sigma_s);
    v->upper=fmaxf(v->upper,v->s+1.96f*v->sigma_s);
    v->faults=s->encoder.faults;
    ++v->updates;
    *out=*v;
    return 1;
}

size_t loc43_batch(void *memory,const Frame43 *frames,size_t n,Fix43 *out) {
    size_t written=0;
    for (size_t i=0;i<n;++i) written+=(size_t)loc43_step(memory,&frames[i],&out[written]);
    return written;
}
