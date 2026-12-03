/* 参数元数据取实际dbg_link.c，只暴露本仿真库内存在的真实变量。 */
#include "dbg_link.h"
#define F32RW(i,n,v,lo,hi,u,sc,d) {i,n,DBG_T_F32,(void*)&v,lo,hi,u,1,sc,d}
#define F32RO(i,n,v,u,sc,d) {i,n,DBG_T_F32,(void*)&v,0,0,u,0,sc,d}
#define U8RW(i,n,v,lo,hi,u,sc,d) {i,n,DBG_T_U8,(void*)&v,lo,hi,u,1,sc,d}
#define U8RO(i,n,v,u,sc,d) {i,n,DBG_T_U8,(void*)&v,0,0,u,0,sc,d}
#define U32RO(i,n,v,u,sc,d) {i,n,DBG_T_U32,(void*)&v,0,0,u,0,sc,d}
static DbgItem sim_items[]={
@PARAMETERS@
};
API int sim_param_count(void){return sizeof(sim_items)/sizeof(sim_items[0]);}
API int sim_param_id(int index){return sim_items[index].id;}
API const char*sim_param_text(int index,int field){return field==0?sim_items[index].name:field==1?sim_items[index].unit:sim_items[index].desc;}
API float sim_param_info(int index,int field){DbgItem*p=&sim_items[index];return field==0?p->type:field==1?p->min:field==2?p->max:field==3?p->rw:p->scope;}
API double sim_get(int id){
 for(int i=0;i<sim_param_count();i++)if(sim_items[i].id==id){DbgItem*p=&sim_items[i];
  return p->type==DBG_T_F32?*(float*)p->ptr:p->type==DBG_T_U8?*(uint8_t*)p->ptr:*(uint32_t*)p->ptr;}
 return NAN;
}
API int sim_set(int id,double v){
 for(int i=0;i<sim_param_count();i++)if(sim_items[i].id==id){DbgItem*p=&sim_items[i];
  if(!p->rw||!isfinite(v)||(p->min!=p->max&&(v<p->min||v>p->max)))return 0;
  if(p->type==DBG_T_F32)*(float*)p->ptr=(float)v;
  else if(p->type==DBG_T_U8)*(uint8_t*)p->ptr=(uint8_t)v;else *(uint32_t*)p->ptr=(uint32_t)v;return 1;}
 return 0;
}
