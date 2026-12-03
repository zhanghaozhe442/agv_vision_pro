/* 独立进程兼容32/64位Python；只通过本地管道通讯。 */
static void json_string(const char*s){putchar('"');for(;*s;s++){
    if(*s=='"'||*s=='\\')putchar('\\');
    if(*s=='\n')fputs("\\n",stdout);else if(*s=='\r')fputs("\\r",stdout);
    else if(*s=='\t')fputs("\\t",stdout);else putchar(*s);
}putchar('"');}
static void json_state(void){
    fputs("{\"values\":[",stdout);
    for(int i=0;i<sim_param_count();i++){double v=sim_get(sim_items[i].id);if(i)putchar(',');printf("%.9g",isfinite(v)?v:0);}
    printf("],\"pose\":[%.9g,%.9g,%.9g],\"wheels\":[",sim_x,sim_y,sim_yaw);
    for(int i=0;i<4;i++)printf("%s%g",i?",":"",sim_wheel(i));
    printf("],\"counts\":[%u,%u,%u],\"routes\":[",sim_tx39,sim_tx43,sim_group_frames);
    for(int i=0;i<13;i++){if(i)putchar(',');putchar('[');for(int f=0;f<9;f++)printf("%s%.9g",f?",":"",sim_route(i,f));putchar(']');}
    fputs("],\"departures\":[",stdout);
    for(int i=0;i<2;i++){
        if(i)putchar(',');
        printf("[%.9g,%.9g,%.9g,%u,%u]",nav_departures[i].target->x,nav_departures[i].target->y,
            nav_departures[i].target->yaw,nav_departures[i].setting->order,nav_departures[i].setting->ready);
    }
    fputs("],\"rects\":[",stdout);
    for(int i=0;i<5;i++){if(i)putchar(',');putchar('[');for(int f=0;f<5;f++)printf("%s%.9g",f?",":"",sim_rect(i,f));putchar(']');}
    printf("],\"peer\":[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u],\"diagnostics\":[",
        peer_state,peer_station,peer_kind,peer_index,peer_slot,peer_color,peer_ring,
        peer_timeouts,peer_seen39,peer_seen43,peer_window);int comma=0;const char*line;
    while((line=sim_trace())){if(comma++)putchar(',');json_string(line);}
    double data[25];while(sim_observation(data)){
        if(comma++)putchar(',');putchar('"');fputs("DS",stdout);
        for(int i=0;i<25;i++){
            if((i>=9&&i<=12)||(i>=17&&i<=21))printf(" %.6g",data[i]);else printf(" %.0f",data[i]);
        }putchar('"');
    }fputs("]}\n",stdout);
}
int main(void){
    char line[256];sim_init();
    while(fgets(line,sizeof(line),stdin)){
        int a=0,b=0,c=0,d=0;float f=0,g=0,h=0;double value=0;
        if(!strncmp(line,"META",4)){
            putchar('[');for(int i=0;i<sim_param_count();i++){
                DbgItem*p=&sim_items[i];if(i)putchar(',');printf("{\"id\":%u,\"name\":",p->id);json_string(p->name);
                fputs(",\"unit\":",stdout);json_string(p->unit);fputs(",\"desc\":",stdout);json_string(p->desc);
                printf(",\"type\":\"%s\",\"min\":%.9g,\"max\":%.9g,\"rw\":%s,\"scope\":\"%c\"}",
                    p->type==DBG_T_F32?"f32":p->type==DBG_T_U8?"u8":"u32",p->min,p->max,p->rw?"true":"false",p->scope);
            }fputs("]\n",stdout);
        }else if(!strncmp(line,"WIRE ",5)){
            uint8_t data[100];int count=0;char *p=line+5;unsigned byte;
            while(count<100&&sscanf(p,"%2x",&byte)==1){data[count++]=(uint8_t)byte;p+=2;}
            sim_wire(data,count);fputs("{\"ok\":1}\n",stdout);
        }else if(sscanf(line,"STEP %d",&a)==1){sim_tick(a);json_state();}
        else if(sscanf(line,"SET %d %lf",&a,&value)==2)printf("{\"ok\":%d}\n",sim_set(a,value));
        else if(sscanf(line,"FAULT %d %d",&a,&b)==2){sim_fault(a,b);fputs("{\"ok\":1}\n",stdout);}
        else if(sscanf(line,"FRAME %d %d %d %d %f",&a,&b,&c,&d,&f)==5){sim_frame(a,b,c,d,f);fputs("{\"ok\":1}\n",stdout);}
        else if(sscanf(line,"POSE %f %f %f",&f,&g,&h)==3){sim_pose(f,g,h);json_state();}
        else if(!strncmp(line,"RESET",5)){sim_init();json_state();}
        else if(!strncmp(line,"STATE",5))json_state();
        else if(!strncmp(line,"QUIT",4))break;
        else fputs("{\"error\":\"unknown command\"}\n",stdout);
        fflush(stdout);
    }return 0;
}
