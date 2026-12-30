#pragma once

namespace metropolis {
// The first lookup descends to a district. Rays reuse its handle until they
// cross a district boundary. Below it, skip empty octants at their native size.
constexpr const char* CityFragment = R"GLSL(
#version 330 core
uniform usampler2D nodes;
uniform usampler2D bricks;
uniform ivec4 grid;       // root, world bits, district bits, leaf bits
uniform int densityOffset;
uniform vec4 camera;      // eye relative to the map center, projection scale
uniform vec4 controls;    // width, height, yaw, tilt
uniform vec4 settings;    // night, atlas width, atlas center
out vec4 color;

uint nodeAt(int index) {return texelFetch(nodes,ivec2(index&4095,index>>12),0).r;}
uint child(uint h,ivec3 c,int bit) {
  ivec3 a=(c>>bit)&1;
  return nodeAt(int(h)*8+4*a.x+2*a.y+a.z);
}
uint district(ivec2 c) {
  uint h=uint(grid.x);
  for(int bit=grid.y-1;bit>=grid.z;--bit) h=child(h,ivec3(c,0),bit);
  return h;
}
ivec2 last=ivec2(-1);
uint tile=0u;

int sampleCell(ivec3 c,out int span) {
  ivec2 key=c.xy>>grid.z;
  if(any(notEqual(key,last))) {
    last=key; tile=district(c.xy);
  }
  uint h=tile;
  for(int bit=grid.z-1;bit>=grid.w;--bit){
    h=child(h,c,bit);
    if(h==0u){span=1<<bit;return 0;}
  }
  span=1;
  ivec3 p=c&((1<<grid.w)-1);
  int index=((((int(h)<<grid.w)+p.x)<<grid.w)+p.y)<<grid.w;
  index+=p.z;
  return int(texelFetch(bricks,ivec2(index&4095,index>>12),0).r);
}

ivec3 base;
struct Hit {vec3 p; vec3 normal; float t; int id;};
Hit traceRay(vec3 start,vec3 dir,int limit) {
  vec3 advance=step(vec3(0.),dir);
  vec3 signs=2.*advance-1.;
  vec3 inv=signs/max(abs(dir),vec3(1.e-7));
  float top=float(1<<grid.z);
  if(start.z>=top && dir.z>=0.) return Hit(start,vec3(0),0.,0);
  float t=start.z>=top ? (top-start.z)*inv.z : 0.;
  vec3 normal=vec3(0,0,1);
  for(int n=0;n<limit;++n) {
    vec3 p=start+dir*(t+0.002+t*5.e-7);
    if(p.z>=top || p.z<0. || t>9600.)break;
    ivec3 cell=base+ivec3(floor(p));
    if(any(lessThan(cell.xy,ivec2(0))) || any(greaterThanEqual(cell.xy,ivec2(1<<grid.y))))break;
    int size;
    int id=sampleCell(cell,size);
    if(id!=0)return Hit(start+t*dir,normal,t,id);
    vec3 edge=vec3((cell&(-size))-base)+advance*float(size);
    vec3 next=(edge-start)*inv;
    t=min(next.x,min(next.y,next.z));
    normal=next.x==t ? vec3(-signs.x,0,0):next.y==t?vec3(0,-signs.y,0):vec3(0,0,-signs.z);
  }
  return Hit(start,normal,t,0);
}

const vec3 paint[21]=vec3[21](
 vec3(0),vec3(.075,.36,.45),vec3(.34,.41,.48),vec3(.15,.20,.26),vec3(.93,.67,.36),
 vec3(.34,.51,.30),vec3(.23,.50,.34),vec3(.11,.33,.27),vec3(.24,.50,.68),
 vec3(.22,.65,.69),vec3(.12,.26,.46),vec3(.74,.42,.27),vec3(1,.79,.38),
 vec3(.95,.91,.78),vec3(.65,.77,.85),vec3(.17,.24,.31),vec3(1,.23,.10),
 vec3(.28,.89,1.),vec3(.94,.21,.10),vec3(.67,.64,.58),vec3(.29,.36,.45));
const vec3 sun=vec3(-.658,-.438,.613);
vec3 sky(vec3 d){
  float glow=pow(max(dot(d,sun),0.),14.);
  vec3 day=mix(vec3(.94,.826,.70),vec3(.25,.62,.87),smoothstep(0.,.32,d.z));
  vec3 night=mix(vec3(.13,.17,.31),vec3(.012,.036,.105),smoothstep(.0,.21,d.z));
  return mix(day,night,settings.x)+glow*vec3(.32,.18,.09);
}
vec3 shade(Hit h,vec3 dir,bool reflection){
  if(h.id==0)return sky(dir);
  float night=settings.x;
  vec3 mat=paint[clamp(h.id,0,20)];
  float diffuse=max(dot(h.normal,sun),0.);
  float lit=1.;
  if(diffuse>0. && !reflection && night<.9) {
    Hit occluder=traceRay(h.p+.01*h.normal,sun,82);
    if(occluder.id!=0)lit=.11;
  }
  float ao=.68+.32*smoothstep(4.,75.,h.p.z);
  vec3 ambient=vec3(.51,.63,.76)*ao*(.87+.18*h.normal.z);
  vec3 day=ambient+lit*diffuse*vec3(.88,.70,.49);
  vec3 evening=vec3(.22,.29,.48)*(.85+.25*h.normal.z-.31*h.normal.x);
  vec3 rgb=mat*mix(day,evening,night);
  if (h.id==8||h.id==9||h.id==10) {
    rgb+=vec3(.11,.14,.18)*smoothstep(20.,120.,h.p.z);
  }
  if(h.id==12||h.id==17||h.id==16)
    rgb=mix(rgb,mat*vec3(1.28,1.06,.9),.60+night*.4);
  if(h.id==18)rgb+=vec3(.31,.034,.015)*night;
  float haze=1.-exp(-pow(h.t*.00117/max(1.,camera.z/220.),1.6));
  vec3 fog=mix(vec3(.94,.826,.70),vec3(.13,.17,.31),night);
  return mix(rgb,fog,haze);
}

vec3 atlas(vec2 uv){
  ivec2 pos=ivec2(floor((vec2(.5)+settings.zw+uv*settings.y)*float(1<<grid.y)));
  if(any(lessThan(pos,ivec2(0)))||any(greaterThanEqual(pos,ivec2(1<<grid.y))))return vec3(.028,.066,.10);
  float z=float(nodeAt(densityOffset+int(district(pos))))/float(1<<(grid.z*2));
  vec3 rgb=z<3.01 ? vec3(.03,.14,.23) : z<5.?vec3(.78,.40,.2) :
    z<9.?vec3(.08,.35,.29) : mix(vec3(.09,.43,.52),vec3(.22,.85,.8),smoothstep(10.,22.,z));
  rgb=mix(rgb,vec3(1.,.84,.47),smoothstep(22.,34.,z));
  vec2 d=abs(uv)*controls.y;
  if(max(d.x,d.y)<10. && min(d.x,d.y)<1.) rgb=vec3(1.);
  return rgb;
}

vec3 render(vec2 uv){
  float a=controls.z, b=controls.w;
  vec3 f=vec3(-sin(a)*cos(b),cos(a)*cos(b),-sin(b));
  vec3 right=vec3(cos(a),sin(a),0.);
  vec3 dir=normalize(f+camera.w*(uv.x*right+uv.y*cross(right,f)));
  base=ivec3(ivec2(floor(camera.xy))+ivec2(1<<(grid.y-1)),0);
  vec3 origin=vec3(fract(camera.xy),camera.z);
  Hit h=traceRay(origin,dir,230);
  vec3 rgb=shade(h,dir,false);
  if(h.id==1 && h.normal.z>0.){
    vec2 p=h.p.xy+vec2(base.xy&2047);
    float ripples=sin(p.x*.52+p.y*1.9)+sin(p.y*2.67-p.x*.25);
    vec3 reflected=normalize(reflect(dir,h.normal)+vec3(.013*ripples,.0,.016*sin(3.*p.y)));
    Hit other=traceRay(h.p+h.normal*.02,reflected,94);
    vec3 water=mix(vec3(.06,.35,.45),vec3(.015,.092,.14),settings.x);
    vec3 reflection=shade(other,reflected,true);
    rgb=mix(water,reflection,clamp(.61+.44*dir.z,.14,.70))+.014*ripples;
    rgb=mix(rgb,sky(dir),smoothstep(475.,1700.,h.t/max(1.,camera.z/220.)));
  }
  rgb*=1.04-.12*dot(uv,uv);
  return rgb;
}

void main(){
  vec2 uv=(gl_FragCoord.xy-.5*controls.xy)/controls.y;
  if(settings.y>0.){color=vec4(atlas(uv),1);return;}
  vec3 sum=vec3(0.);
  for(int i=0;i<4;++i){
    vec2 jitter=vec2((i&1)*2-1,(i>>1)*2-1)*.25;
    sum+=render(uv+jitter/controls.y);
  }
  color=vec4(sum*.25,1.);
}
)GLSL";
}  // namespace metropolis
