#include "lc_manual_fit.h"
#include <string.h>
#include <math.h>
static unsigned min_u(unsigned a,unsigned b){return a<b?a:b;}
static unsigned max_u(unsigned a,unsigned b){return a>b?a:b;}
static float median(float a,float b,float c){
    if(a>b){float t=a;a=b;b=t;}if(b>c){float t=b;b=c;c=t;}return a>b?a:b;
}
static uint8_t fit_side(const LC_ManualData *d,unsigned side,LC_SideConfig *s)
{
    uint8_t has_post=(d->count[LC_MANUAL_POST]==LC_MANUAL_REPEATS);
    unsigned start_k=has_post?0U:1U;
    unsigned noise=0,post_min=4095,post_max=0,wall_min=4095;
    float pos[3][3];
    for(unsigned k=start_k;k<3U;k++)for(unsigned r=0;r<3U;r++){
        const uint16_t *v=d->adc[k][r][side];unsigned peak=0;
        for(unsigned i=0;i<LC_MANUAL_BINS;i++){
            if(v[i]>=4090)return 0;
            peak=max_u(peak,v[i]);
            if((k==LC_MANUAL_ENTER && i<=10) ||
               (k==LC_MANUAL_LOST && i>=80) ||
               (k==LC_MANUAL_POST && (i<=10 || i>=80)))noise=max_u(noise,v[i]);
        }
        if(k==LC_MANUAL_POST){post_min=min_u(post_min,peak);post_max=max_u(post_max,peak);}
        else wall_min=min_u(wall_min,peak);
    }
    if(has_post){
        if(post_min<noise+24U || wall_min<post_max+30U)return 0;
        s->t_fall=(uint16_t)(noise+(post_min-noise)/3U);
        s->t_post=(uint16_t)(noise+2U*(post_min-noise)/3U);
        s->t_wall=(uint16_t)(post_max+(wall_min-post_max)/2U);
    }else{
        if(wall_min<noise+60U)return 0;
        s->t_fall=(uint16_t)(noise+(wall_min-noise)/3U);
        s->t_wall=(uint16_t)(noise+2U*(wall_min-noise)/3U);
        s->t_post=(uint16_t)((s->t_fall+s->t_wall)/2U);
    }
    if(!s->t_fall)s->t_fall=1;
    for(unsigned k=start_k;k<3U;k++)for(unsigned r=0;r<3U;r++){
        const uint16_t *v=d->adc[k][r][side];unsigned state=0,open=0,events=0;
        if(k==LC_MANUAL_LOST && v[0]<=s->t_wall)return 0;
        if(k!=LC_MANUAL_LOST && v[0]>=s->t_fall)return 0;
        if(k==LC_MANUAL_ENTER && v[90]<=s->t_wall)return 0;
        if(k!=LC_MANUAL_ENTER && v[90]>=s->t_fall)return 0;
        for(unsigned i=0;i<LC_MANUAL_BINS;i++){
            unsigned event=0;
            if(v[i]>s->t_wall){if(state!=2 && open)event=3;state=2;}
            else if(has_post && v[i]>s->t_post && state==0)state=1;
            if(v[i]<s->t_fall){if(state)event=state==2?2:1;state=0;open=1;}
            if(event){
                if(event!=k+1 || !i || ++events!=1)return 0;
                float th=event==3?s->t_wall:s->t_fall;
                float delta=(float)v[i]-(float)v[i-1];
                if(delta==0)return 0;
                pos[k][r]=2.0f*((float)(i-1)+(th-v[i-1])/delta);
            }
        }
        if(events!=1 || pos[k][r]<90.0f || pos[k][r]>165.0f)return 0;
    }
    for(unsigned k=start_k;k<3U;k++){
        float lo=fminf(pos[k][0],fminf(pos[k][1],pos[k][2]));
        float hi=fmaxf(pos[k][0],fmaxf(pos[k][1],pos[k][2]));
        if(hi-lo>8.0f)return 0;
    }
    s->x_edge_post_mm=has_post?median(pos[0][0],pos[0][1],pos[0][2]):0.0f;
    s->x_edge_wall_mm=median(pos[1][0],pos[1][1],pos[1][2]);
    s->x_edge_wall_enter_mm=median(pos[2][0],pos[2][1],pos[2][2]);
    s->enabled=1;
    return 1;
}
uint8_t LC_ManualFit(const LC_ManualData *d,LC_Config *out){
    LC_Config c;
    if(!d||!out)return 0;
    if((d->count[0]!=0U && d->count[0]!=3U) || d->count[1]!=3U || d->count[2]!=3U)return 0;
    memset(&c,0,sizeof c);LC_GetDefaultConfig(&c);
    if(!fit_side(d,0,&c.left)||!fit_side(d,1,&c.right)||!LC_ConfigValid(&c))return 0;
    *out=c;return 1;
}
