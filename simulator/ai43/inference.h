#ifndef AI43_INFERENCE_H
#define AI43_INFERENCE_H

#include "features.h"

enum { AI43_MAX_INPUT=AI43_FRAMES*AI43_FIELDS, AI43_MAX_HIDDEN=128, AI43_MAX_LAYERS=4 };
enum { AI43_LR=0, AI43_ARC=1, AI43_RESIDUAL=2, AI43_MIXED=3 };

typedef struct {
    uint16_t inputs, outputs;
    uint8_t bits;
    int32_t multiplier_q24;
    const void *weights;
    const int64_t *bias;
} AI43Layer;

typedef struct {
    uint16_t inputs, layers;
    const uint16_t *feature_indices;
    const AI43Layer *layer;
} AI43Network;

typedef struct {
    int8_t input[AI43_MAX_INPUT];
    int16_t h0[AI43_MAX_HIDDEN], h1[AI43_MAX_HIDDEN];
} AI43Scratch;

static inline int16_t ai43_requant(int64_t sum,int32_t multiplier,bool relu) {
    int64_t prod=sum*(int64_t)multiplier;
    int64_t value=(prod<0 ? -((-prod+(1LL<<23))>>24) : (prod+(1LL<<23))>>24);
    if (value>32767) return 32767;
    if (value<0 && relu) return 0;
    return value< -32767 ? -32767 : (int16_t)value;
}

/* Contiguous int8 frames or the live ring may feed the same implementation. */
static inline bool ai43_infer(const AI43Network *net,AI43Scratch *scratch,const int8_t *vector,
                             const AI43History *history,int16_t out[2]) {
    if (!net||!net->inputs||net->inputs>AI43_MAX_INPUT||!net->layers||net->layers>AI43_MAX_LAYERS) return false;
    if (!vector) {
        if (!history||!net->feature_indices) return false;
        for (unsigned i=0;i<net->inputs;++i) {
            unsigned index=net->feature_indices[i];
            if (index>=AI43_MAX_INPUT) return false;
            scratch->input[i]=ai43_frame(history,index/AI43_FIELDS)[index%AI43_FIELDS];
        }
        vector=scratch->input;
    }
    const int16_t *from=0;
    unsigned width=net->inputs;
    for (unsigned j=0;j<net->layers;++j) {
        const AI43Layer *layer=&net->layer[j];
        int16_t *to=j&1U ? scratch->h1 : scratch->h0;
        bool last=j+1U==net->layers;
        if (layer->inputs!=width||!layer->outputs||layer->outputs>AI43_MAX_HIDDEN||
            (last&&layer->outputs!=2)||(layer->bits!=8&&layer->bits!=16)||layer->multiplier_q24<=0) return false;
        for (unsigned o=0;o<layer->outputs;++o) {
            unsigned start=o*width;
            int64_t sum=layer->bias[o];
            if (layer->bits==8) {
                const int8_t *w=(const int8_t *)layer->weights+start;
                if (from) for (unsigned i=0;i<width;++i) sum+=(int32_t)w[i]*from[i];
                else for (unsigned i=0;i<width;++i) sum+=(int32_t)w[i]*vector[i];
            } else {
                const int16_t *w=(const int16_t *)layer->weights+start;
                if (from) for (unsigned i=0;i<width;++i) sum+=(int32_t)w[i]*from[i];
                else for (unsigned i=0;i<width;++i) sum+=(int32_t)w[i]*vector[i];
            }
            int64_t bound=INT64_MAX/layer->multiplier_q24-(1LL<<23);
            if (sum>bound||sum< -bound) return false;
            to[o]=ai43_requant(sum,layer->multiplier_q24,!last);
        }
        from=to;
        width=layer->outputs;
    }
    out[0]=from[0]; out[1]=from[1];
    return true;
}

#endif
