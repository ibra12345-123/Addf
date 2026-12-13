/* ================= MILE ZERO — المرحلة 1: المحرك ================= */
'use strict';
const PI=Math.PI, TAU=PI*2;
const clamp=(v,a,b)=>v<a?a:v>b?b:v;
const lerp=(a,b,t)=>a+(b-a)*t;
const sstep=(a,b,x)=>{const t=clamp((x-a)/(b-a),0,1);return t*t*(3-2*t);};
const sign=v=>v<0?-1:1;
function angDiff(a,b){let d=(b-a)%TAU;if(d>PI)d-=TAU;if(d<-PI)d+=TAU;return d;}
function mulberry(a){return function(){a|=0;a=a+0x6D2B79F5|0;let t=Math.imul(a^a>>>15,1|a);t=t+Math.imul(t^t>>>7,61|t)^t;return((t^t>>>14)>>>0)/4294967296;};}
function hash2(x,y,s){let h=Math.imul(x|0,374761393)+Math.imul(y|0,668265263)+Math.imul((s|0)+1013,1274126177);h=Math.imul(h^(h>>>13),1274126177);return((h^(h>>>16))>>>0);}
function vnoise(x,y,s){const xi=Math.floor(x),yi=Math.floor(y),xf=x-xi,yf=y-yi;const u=xf*xf*(3-2*xf),v=yf*yf*(3-2*yf);
 const a=hash2(xi,yi,s)/4294967296,b=hash2(xi+1,yi,s)/4294967296,c=hash2(xi,yi+1,s)/4294967296,d=hash2(xi+1,yi+1,s)/4294967296;
 return lerp(lerp(a,b,u),lerp(c,d,u),v);}
function fbm(x,y,s){return vnoise(x,y,s)*0.55+vnoise(x*2.07,y*2.07,s+7)*0.28+vnoise(x*4.3,y*4.3,s+13)*0.17;}

/* ---- مصفوفات (column-major) ---- */
const M4={
 id(){const o=new Float64Array(16);o[0]=o[5]=o[10]=o[15]=1;return o;},
 _t:new Float64Array(16),
 mul(o,a,b){const t=M4._t;for(let c=0;c<4;c++)for(let r=0;r<4;r++)t[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];o.set(t);return o;},
 persp(o,fov,asp,n,f){const t=1/Math.tan(fov/2);o.fill(0);o[0]=t/asp;o[5]=t;o[10]=(f+n)/(n-f);o[11]=-1;o[14]=2*f*n/(n-f);return o;},
 look(o,ex,ey,ez,cx,cy,cz){let zx=ex-cx,zy=ey-cy,zz=ez-cz;let l=Math.hypot(zx,zy,zz)||1;zx/=l;zy/=l;zz/=l;
  let xx=zz,xy=0,xz=-zx;l=Math.hypot(xx,xz)||1;xx/=l;xz/=l; // up = (0,1,0)
  const yx=zy*xz-zz*xy,yy=zz*xx-zx*xz,yz=zx*xy-zy*xx;
  o[0]=xx;o[1]=yx;o[2]=zx;o[3]=0;o[4]=xy;o[5]=yy;o[6]=zy;o[7]=0;o[8]=xz;o[9]=yz;o[10]=zz;o[11]=0;
  o[12]=-(xx*ex+xy*ey+xz*ez);o[13]=-(yx*ex+yy*ey+yz*ez);o[14]=-(zx*ex+zy*ey+zz*ez);o[15]=1;return o;},
 trans(o,x,y,z){o.fill(0);o[0]=o[5]=o[10]=o[15]=1;o[12]=x;o[13]=y;o[14]=z;return o;},
 rotX(o,a){const c=Math.cos(a),s=Math.sin(a);o.fill(0);o[0]=1;o[5]=c;o[6]=s;o[9]=-s;o[10]=c;o[15]=1;return o;},
 rotY(o,a){const c=Math.cos(a),s=Math.sin(a);o.fill(0);o[0]=c;o[2]=-s;o[5]=1;o[8]=s;o[10]=c;o[15]=1;return o;},
 rotZ(o,a){const c=Math.cos(a),s=Math.sin(a);o.fill(0);o[0]=c;o[1]=s;o[4]=-s;o[5]=c;o[10]=1;o[15]=1;return o;},
 // T * Ry(yaw) * Rx(-pitch) * Rz(roll)  (pitch>0 = رأس السيارة لفوق)
 trs(o,x,y,z,yaw,pitch,roll,s){s=s||1;const cy=Math.cos(yaw),sy=Math.sin(yaw),cx=Math.cos(-pitch),sx=Math.sin(-pitch),cz=Math.cos(roll),sz=Math.sin(roll);
  // Rx*Rz
  const a00=cz,a01=-sz,a02=0,a10=cx*sz,a11=cx*cz,a12=-sx,a20=sx*sz,a21=sx*cz,a22=cx;
  // Ry*(Rx*Rz)
  const r00=cy*a00+sy*a20,r01=cy*a01+sy*a21,r02=cy*a02+sy*a22,r10=a10,r11=a11,r12=a12,r20=-sy*a00+cy*a20,r21=-sy*a01+cy*a21,r22=-sy*a02+cy*a22;
  o[0]=r00*s;o[1]=r10*s;o[2]=r20*s;o[3]=0;o[4]=r01*s;o[5]=r11*s;o[6]=r21*s;o[7]=0;o[8]=r02*s;o[9]=r12*s;o[10]=r22*s;o[11]=0;o[12]=x;o[13]=y;o[14]=z;o[15]=1;return o;}
};
const _T1=M4.id(),_T2=M4.id(),_T3=M4.id();

/* ---- ألوان (sRGB -> linear) ---- */
const _cc={};
function col(h){if(Array.isArray(h))return h;if(_cc[h])return _cc[h];let n=typeof h==='string'?parseInt(h.slice(1),16):h;
 const r=Math.pow(((n>>16)&255)/255,2.2),g=Math.pow(((n>>8)&255)/255,2.2),b=Math.pow((n&255)/255,2.2);return _cc[h]=[r,g,b];}
function mixc(a,b,t){return [a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+(b[2]-a[2])*t];}
function shade(c,k){return [c[0]*k,c[1]*k,c[2]*k];}
// خامات: [لمعان, توهج ذاتي, تأثر بالمطر]
const MAT={flat:[0.04,0,0],paint:[0.5,0,0.3],glass:[0.85,0,0.2],chrome:[0.9,0,0],rubber:[0.02,0,0],light:[0.3,1,0],tail:[0.3,0.9,0],road:[0.06,0,1],ground:[0.0,0,0.5],metal:[0.35,0,0.2],rust:[0.03,0,0],emit:[0,1,0],wall:[0.03,0,0.15],pane:[0.84,0,0.25]};

/* ================= صانع المجسمات ================= */
class MB{
 constructor(){this.a=[];this.T=null;}
 setT(m){this.T=m;return this;} clearT(){this.T=null;return this;}
 _v(p,n,c,m){const T=this.T;let x=p[0],y=p[1],z=p[2],nx=n[0],ny=n[1],nz=n[2];
  if(T){const X=T[0]*x+T[4]*y+T[8]*z+T[12],Y=T[1]*x+T[5]*y+T[9]*z+T[13],Z=T[2]*x+T[6]*y+T[10]*z+T[14];
   const NX=T[0]*nx+T[4]*ny+T[8]*nz,NY=T[1]*nx+T[5]*ny+T[9]*nz,NZ=T[2]*nx+T[6]*ny+T[10]*nz;x=X;y=Y;z=Z;nx=NX;ny=NY;nz=NZ;}
  this.a.push(x,y,z,nx,ny,nz,c[0],c[1],c[2],m[0],m[1],m[2]);}
 tri(p0,p1,p2,c,m,ref){c=col(c);m=m||MAT.flat;
  let ux=p1[0]-p0[0],uy=p1[1]-p0[1],uz=p1[2]-p0[2],vx=p2[0]-p0[0],vy=p2[1]-p0[1],vz=p2[2]-p0[2];
  let nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,nz=ux*vy-uy*vx;const l=Math.hypot(nx,ny,nz);if(l<1e-10)return;nx/=l;ny/=l;nz/=l;
  if(ref&&(nx*(p0[0]-ref[0])+ny*(p0[1]-ref[1])+nz*(p0[2]-ref[2]))<0){const t=p1;p1=p2;p2=t;nx=-nx;ny=-ny;nz=-nz;}
  const n=[nx,ny,nz];this._v(p0,n,c,m);this._v(p1,n,c,m);this._v(p2,n,c,m);}
 quad(p0,p1,p2,p3,c,m,ref){this.tri(p0,p1,p2,c,m,ref);this.tri(p0,p2,p3,c,m,ref);}
 box(cx,cy,cz,sx,sy,sz,c,m,tap){ // tap: تضييق الوجه العلوي (نسبة)
  const x=sx/2,y=sy/2,z=sz/2,t=tap===undefined?1:tap,ref=[cx,cy,cz];
  const P=(i,j,k)=>[cx+i*x*(j>0?t:1),cy+j*y,cz+k*z*(j>0?t:1)];
  const q=(a,b,cc,d)=>this.quad(a,b,cc,d,c,m,ref);
  q(P(-1,-1,-1),P(1,-1,-1),P(1,1,-1),P(-1,1,-1));q(P(-1,-1,1),P(1,-1,1),P(1,1,1),P(-1,1,1));
  q(P(-1,-1,-1),P(-1,-1,1),P(-1,1,1),P(-1,1,-1));q(P(1,-1,-1),P(1,-1,1),P(1,1,1),P(1,1,-1));
  q(P(-1,1,-1),P(1,1,-1),P(1,1,1),P(-1,1,1));q(P(-1,-1,-1),P(1,-1,-1),P(1,-1,1),P(-1,-1,1));}
 // اسطوانة على محور ax
 cyl(ax,cx,cy,cz,r,len,seg,c,m,cap,r2){const ring=[];const h=len/2;r2=r2===undefined?r:r2;
  const pt=(t,k,rr)=>{const a=k/seg*TAU,u=Math.cos(a)*rr,v=Math.sin(a)*rr;return ax==='x'?[cx+t,cy+u,cz+v]:ax==='y'?[cx+u,cy+t,cz+v]:[cx+u,cy+v,cz+t];};
  const ref=[cx,cy,cz];
  for(let k=0;k<seg;k++){this.quad(pt(-h,k,r),pt(-h,k+1,r),pt(h,k+1,r2),pt(h,k,r2),c,m,ref);
   if(cap!==false){const cc=cap?cap:c;this.tri(pt(h,k,r2),pt(h,k+1,r2),pt(h,0,0.0001),cc,m,ref);this.tri(pt(-h,k,r),pt(-h,k+1,r),pt(-h,0,0.0001),cc,m,ref);}}}
 cone(cx,cy,cz,r,h,seg,c,m,base){const ref=[cx,cy+h*0.3,cz];
  for(let k=0;k<seg;k++){const a=k/seg*TAU,b=(k+1)/seg*TAU;
   this.tri([cx+Math.cos(a)*r,cy,cz+Math.sin(a)*r],[cx+Math.cos(b)*r,cy,cz+Math.sin(b)*r],[cx,cy+h,cz],c,m,ref);
   if(base!==false)this.tri([cx+Math.cos(a)*r,cy,cz+Math.sin(a)*r],[cx+Math.cos(b)*r,cy,cz+Math.sin(b)*r],[cx,cy,cz],c,m,[cx,cy+1,cz]);}}
 sphere(cx,cy,cz,rx,ry,rz,la,lo,c,m){const ref=[cx,cy,cz];
  const P=(i,j)=>{const t=i/la*PI,a=j/lo*TAU;return[cx+Math.sin(t)*Math.cos(a)*rx,cy+Math.cos(t)*ry,cz+Math.sin(t)*Math.sin(a)*rz];};
  for(let i=0;i<la;i++)for(let j=0;j<lo;j++)this.quad(P(i,j),P(i+1,j),P(i+1,j+1),P(i,j+1),c,m,ref);}
 // سقف جملوني (prism) على طول z
 gable(cx,cy,cz,sx,h,sz,c,m,c2){const x=sx/2,z=sz/2,ref=[cx,cy+h*0.3,cz];
  this.quad([cx-x,cy,cz-z],[cx-x,cy,cz+z],[cx,cy+h,cz+z],[cx,cy+h,cz-z],c,m,ref);
  this.quad([cx+x,cy,cz-z],[cx+x,cy,cz+z],[cx,cy+h,cz+z],[cx,cy+h,cz-z],c,m,ref);
  this.tri([cx-x,cy,cz-z],[cx+x,cy,cz-z],[cx,cy+h,cz-z],c2||c,m,ref);this.tri([cx-x,cy,cz+z],[cx+x,cy,cz+z],[cx,cy+h,cz+z],c2||c,m,ref);}
 // loft: مقاطع شبه منحرفة {z,y0,y1,w0,w1,xo} ; opt.seg(i)->{top,side,bot,tm,sm}
 loft(st,opt){opt=opt||{};const SUB=3,ks=['z','y0','y1','w0','w1','xo'];
  const get=(i,k)=>{const q=st[Math.max(0,Math.min(st.length-1,i))];return q[k]||0;};
  const itp=(i,t,k)=>{const p0=get(i-1,k),p1=get(i,k),p2=get(i+1,k),p3=get(i+2,k);if(k==='z')return p1+(p2-p1)*t;
   const m1=(p2-p0)*.4,m2=(p3-p1)*.4,t2=t*t,t3=t2*t,v=(2*t3-3*t2+1)*p1+(t3-2*t2+t)*m1+(-2*t3+3*t2)*p2+(t3-t2)*m2,ex=Math.abs(p2-p1)*.1;return Math.max(Math.min(p1,p2)-ex,Math.min(Math.max(p1,p2)+ex,v));};
  const sc=[];for(let i=0;i<st.length-1;i++)for(let j=0;j<SUB;j++){const o={seg:i};for(const k of ks)o[k]=itp(i,j/SUB,k);sc.push(o);}
  {const L=st[st.length-1];sc.push({z:L.z,y0:L.y0,y1:L.y1,w0:L.w0,w1:L.w1,xo:L.xo||0,seg:st.length-2});}
  const P=q=>{const x=q.xo||0,dy=Math.max(0,q.y1-q.y0),hb=Math.min(.14,dy*.16),ht=Math.min(.11,dy*.2),n=.94;
   return[[x-q.w0*n,q.y0,q.z],[x-q.w0,q.y0+hb,q.z],[x-q.w1,q.y1-ht,q.z],[x-q.w1*n,q.y1,q.z],[x+q.w1*n,q.y1,q.z],[x+q.w1,q.y1-ht,q.z],[x+q.w0,q.y0+hb,q.z],[x+q.w0*n,q.y0,q.z]];};
  for(let i=0;i<sc.length-1;i++){const A=sc[i],B=sc[i+1],pa=P(A),pb=P(B),si=A.seg,sg=opt.seg?opt.seg(si):opt;
   const ref=[(A.xo||0),(A.y0+A.y1+B.y0+B.y1)/4,(A.z+B.z)/2];
   const top=sg.top||opt.top,side=sg.side||opt.side||top,bot=sg.bot||opt.bot||side,tm=sg.tm||opt.tm||MAT.paint,sm=sg.sm||opt.sm||MAT.paint;
   if(!(opt.noTop&&opt.noTop(si))){this.quad(pa[3],pa[4],pb[4],pb[3],top,tm,ref);this.quad(pa[2],pa[3],pb[3],pb[2],top,tm,ref);this.quad(pa[5],pa[4],pb[4],pb[5],top,tm,ref);}
   else{this.quad(pa[2],pa[3],pb[3],pb[2],side,sm,ref);this.quad(pa[5],pa[4],pb[4],pb[5],side,sm,ref);}
   this.quad(pa[0],pa[1],pb[1],pb[0],side,sm,ref);this.quad(pa[1],pa[2],pb[2],pb[1],side,sm,ref);
   this.quad(pa[7],pa[6],pb[6],pb[7],side,sm,ref);this.quad(pa[6],pa[5],pb[5],pb[6],side,sm,ref);
   this.quad(pa[0],pa[7],pb[7],pb[0],bot,MAT.flat,ref);}
  if(opt.capR){const q=sc[0];this.poly(P(q),opt.capR,opt.capRM||MAT.paint,[0,(q.y0+q.y1)/2,q.z+5]);}
  if(opt.capF){const q=sc[sc.length-1];this.poly(P(q),opt.capF,opt.capFM||MAT.paint,[0,(q.y0+q.y1)/2,q.z-5]);}}
 // مضلع مسطح (عدة نقاط) مع ref
 poly(pts,c,m,ref){for(let i=1;i<pts.length-1;i++)this.tri(pts[0],pts[i],pts[i+1],c,m,ref);}
 get n(){return this.a.length/12;}
smooth(thr,v0,v1){const a=this.a,K=new Map();v0=v0||0;v1=v1===undefined?a.length/12:v1;
  for(let v=v0;v<v1;v++){const o=v*12,k=Math.round(a[o]*40)+','+Math.round(a[o+1]*40)+','+Math.round(a[o+2]*40);let b=K.get(k);if(!b)K.set(k,b=[]);b.push(v);}
  const nn=new Map();for(const b of K.values()){if(b.length<2)continue;for(const i of b){const oi=i*12;let sx=0,sy=0,sz=0;for(const j of b){const oj=j*12;if(a[oi+3]*a[oj+3]+a[oi+4]*a[oj+4]+a[oi+5]*a[oj+5]>thr){sx+=a[oj+3];sy+=a[oj+4];sz+=a[oj+5];}}const l=Math.hypot(sx,sy,sz)||1;nn.set(i,[sx/l,sy/l,sz/l]);}}
  for(const[i,q]of nn){const o=i*12;a[o+3]=q[0];a[o+4]=q[1];a[o+5]=q[2];}}
 finish(gl,sm,org){if(sm)this.smooth(sm);if(org){const a=this.a;for(let i=0;i<a.length;i+=12){a[i]-=org[0];a[i+2]-=org[1];}}const f=new Float32Array(this.a);const buf=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buf);gl.bufferData(gl.ARRAY_BUFFER,f,gl.STATIC_DRAW);return{buf,n:f.length/12,gl,org};}
}
function freeMesh(m){if(m&&m.buf){m.gl.deleteBuffer(m.buf);m.buf=null;}}

/* ================= الرسم ================= */
const _U32=new Float32Array(16);function m32(m){for(let i=0;i<16;i++)_U32[i]=m[i];return _U32;}
const R={gl:null,cv:null,W:1280,H:720,P:{},vp:M4.id(),vpAbs:M4.id(),view2:M4.id(),org:[0,0],camAbs:[0,0,0],proj:M4.id(),view:M4.id(),cam:[0,0,0],scale:1,
 env:null,calls:0,tris:0};
const VS_MESH=`attribute vec3 aPos,aNrm,aCol,aMat;uniform mat4 uVP,uModel;varying vec3 vW,vN,vC,vM;
void main(){vec4 w=uModel*vec4(aPos,1.);vW=w.xyz;vN=(uModel*vec4(aNrm,0.)).xyz;vC=aCol;vM=aMat;gl_Position=uVP*w;}`;
const FS_MESH=`precision highp float;varying vec3 vW,vN,vC,vM;
uniform vec3 uCam,uSunDir,uSunCol,uAmbT,uAmbG,uFogCol,uSkyT,uSkyH,uSpotPos,uSpotDir,uOff;
uniform float uFogDen,uWet,uSpotOn,uEmit,uAlpha,uSun,uPass;
uniform sampler2D uT0,uT1,uT2,uT3;
float h3(vec3 p){return fract(sin(dot(p,vec3(12.9898,78.233,37.719)))*43758.5453);}
float vn3(vec3 p){vec3 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(mix(h3(i),h3(i+vec3(1,0,0)),f.x),mix(h3(i+vec3(0,1,0)),h3(i+vec3(1,1,0)),f.x),f.y),mix(mix(h3(i+vec3(0,0,1)),h3(i+vec3(1,0,1)),f.x),mix(h3(i+vec3(0,1,1)),h3(i+vec3(1,1,1)),f.x),f.y),f.z);}
void main(){
 float pane=step(.835,vM.x)*step(vM.x,.845);if(uPass<.5){if(pane>.5)discard;}else{if(pane<.5)discard;}
 vec3 n=normalize(vN);vec3 V=uCam-vW;float d=length(V);V/=d;
 float gnd=step(vM.x,.001)*step(.4,vM.z)*step(vM.z,.6),rd=step(.9,vM.z),wl=step(abs(vM.x-.03),.005)*step(vM.z,.2);
 float lodk=1.-smoothstep(30.,170.,d);float nz=.5;float amt=(gnd*.55+rd*.32+wl*.3+.06)*lodk;
 vec3 an=abs(n);vec3 wpp=vW+uOff;vec2 uvt=an.y>.65?wpp.xz:(an.x>an.z?wpp.zy:wpp.xy);vec3 tx=vec3(1.);float lodt=1.-smoothstep(70.,300.,d);
 if(rd>.5){tx=texture2D(uT1,uvt*.33).rgb*texture2D(uT1,uvt*.047).rgb*4.;
  float cn1=vn3(vec3(uvt*2.3,1.7)),cn2=vn3(vec3(uvt*5.1+17.0,4.4));
  float crack=(1.0-smoothstep(0.0,0.045,abs(cn1-0.5)))*step(0.3,cn2)+(1.0-smoothstep(0.0,0.03,abs(cn2-0.46)))*step(0.5,cn1);
  float patch=smoothstep(0.62,0.74,vn3(vec3(uvt*.6,9.1)))*0.22;
  tx*=1.0-clamp(crack*0.6+patch,0.0,0.75);}
 else if(gnd>.5){float steep=smoothstep(.88,.58,n.y);tx=texture2D(uT0,uvt*.17).rgb*texture2D(uT0,uvt*.023).rgb*4.;if(steep>.02)tx=mix(tx,texture2D(uT2,uvt*.12).rgb*2.2,steep);}
 else if(wl>.5){tx=texture2D(uT3,uvt*.3).rgb*texture2D(uT3,uvt*.06).rgb*4.;}
 tx=mix(vec3(dot(tx,vec3(.3333))),tx,.4);tx=mix(vec3(1.),tx,lodt);
 vec3 vC2=vC*(1.+(nz-.5)*amt*.9)*tx;
 vec3 amb=mix(uAmbG,uAmbT,n.y*0.5+0.5);
 float nl=max(dot(n,uSunDir),0.0);
 vec3 col=vC2*(amb+uSunCol*nl*(.55+.45*smoothstep(-.1,.5,n.y+.3)));
 float spec=vM.x+vM.z*uWet*0.75;
 vec3 Rf=reflect(-V,n);
 float fr=pow(1.0-max(dot(n,V),0.0),3.0);
 vec3 env=mix(uSkyH,uSkyT,clamp(Rf.y*1.4,0.0,1.0));
 if(Rf.y<0.0)env=mix(uSkyH,uAmbG*0.7,clamp(-Rf.y*2.0,0.0,1.0));
 float refl=clamp(spec*(0.22+0.78*fr),0.0,1.0);
 col=mix(col,env,refl*0.85);
 col+=uSunCol*pow(max(dot(Rf,uSunDir),0.0),28.0)*spec*uSun*1.4;
 col*=1.0-uWet*vM.z*0.38;
 col+=vC*vM.y*uEmit;
 vec3 tl=uSpotPos-vW;float dd=length(tl);vec3 tn=tl/dd;
 float cone=smoothstep(0.68,0.94,dot(-tn,uSpotDir));
 vec3 Rsp=reflect(-tn,n);float spotSpec=pow(max(dot(Rsp,V),0.0),22.0)*(0.5+spec*2.2);
 col+=vC*vec3(1.0,0.93,0.78)*cone*(1.0/(1.0+dd*dd*(uSpotOn>1.5?0.00035:0.0016)))*(max(dot(n,tn),0.14)+spotSpec)*uSpotOn*3.1*(1.0+spec*1.6);
 float f=1.0-exp(-pow(d*uFogDen,1.5));
 col=mix(col,uFogCol,clamp(f,0.0,1.0));
 col*=1.28;col=(col*(2.51*col+.03))/(col*(2.43*col+.59)+.14);float lu=dot(col,vec3(.299,.587,.114));col=mix(vec3(lu),col,1.18);col=pow(clamp(col,0.,1.),vec3(0.4545));
 gl_FragColor=vec4(col,pane>.5?clamp(.26+fr*.5,0.,.8):uAlpha);}`;
const VS_SKY=`attribute vec3 aPos;uniform mat4 uVP;uniform vec3 uCam;varying vec3 vD;
void main(){vD=aPos;vec4 p=uVP*vec4(aPos*900.+uCam,1.);gl_Position=p.xyww*vec4(1.,1.,0.9999,1.);}`;
const FS_SKY=`precision highp float;varying vec3 vD;uniform vec3 uSkyT,uSkyH,uSunDir,uSunCol,uFogCol,uCloudCol;uniform float uStars,uCloud,uTime,uSun,uHaze;
float h21(vec2 p){return fract(sin(dot(p,vec2(127.1,311.7)))*43758.5453);}
float vn(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(h21(i),h21(i+vec2(1,0)),f.x),mix(h21(i+vec2(0,1)),h21(i+vec2(1,1)),f.x),f.y);}
float fb(vec2 p){return vn(p)*.55+vn(p*2.03)*.28+vn(p*4.1)*.17;}
void main(){vec3 d=normalize(vD);float h=d.y;
 vec3 col=mix(uSkyH,uSkyT,pow(clamp(h,0.,1.),0.55));
 if(h<0.)col=uSkyH;
 float sd=max(dot(d,uSunDir),0.);
 col+=uSunCol*(pow(sd,900.)*6.+pow(sd,10.)*0.22)*uSun;
 vec3 sp=floor(d*140.);float hs=fract(sin(dot(sp,vec3(12.9898,78.233,37.719)))*43758.5453);
 col+=vec3(step(0.9972,hs)*uStars*smoothstep(0.02,0.25,h));
 float md=dot(d,-uSunDir);col+=vec3(0.75,0.8,0.9)*smoothstep(0.9993,0.9997,md)*uStars;
 if(h>0.015){vec2 uv=d.xz/(h+0.18)*0.9+vec2(uTime*0.008,uTime*0.003);float n=fb(uv*1.6);
  float c=smoothstep(1.0-uCloud*0.95-0.02,1.0-uCloud*0.95+0.2,n);col=mix(col,uCloudCol,c*smoothstep(0.015,0.2,h)*0.92);}
 col=mix(col,uFogCol,uHaze*(1.-clamp(h*2.5,0.,1.)));
 gl_FragColor=vec4(pow(col,vec3(0.4545)),1.);}`;
const VS_PT=`attribute vec4 aP;attribute vec4 aC;uniform mat4 uVP;uniform float uScale;uniform vec3 uShift;varying vec4 vC;
void main(){vec4 p=uVP*vec4(aP.xyz+uShift,1.);gl_Position=p;gl_PointSize=min(aP.w*uScale/max(p.w,0.1),160.);vC=aC;}`;
const FS_PT=`precision mediump float;varying vec4 vC;void main(){vec2 c=gl_PointCoord-.5;float r=length(c)*2.;float a=smoothstep(1.,0.25,r)*vC.a;gl_FragColor=vec4(vC.rgb,a);}`;
const VS_BS=`attribute vec3 aP;attribute vec4 aC;uniform mat4 uVP;uniform vec3 uShift;varying vec4 vC;void main(){vC=aC;gl_Position=uVP*vec4(aP+uShift,1.);}`;
const FS_BS=`precision mediump float;varying vec4 vC;void main(){gl_FragColor=vC;}`;

function mkProg(gl,vs,fs){const p=gl.createProgram();for(const[t,s]of[[gl.VERTEX_SHADER,vs],[gl.FRAGMENT_SHADER,fs]]){const sh=gl.createShader(t);gl.shaderSource(sh,s);gl.compileShader(sh);
  if(!gl.getShaderParameter(sh,gl.COMPILE_STATUS))throw new Error('shader: '+gl.getShaderInfoLog(sh));gl.attachShader(p,sh);}
 gl.linkProgram(p);if(!gl.getProgramParameter(p,gl.LINK_STATUS))throw new Error('link: '+gl.getProgramInfoLog(p));
 const U={},A={};const nu=gl.getProgramParameter(p,gl.ACTIVE_UNIFORMS);for(let i=0;i<nu;i++){const u=gl.getActiveUniform(p,i);U[u.name]=gl.getUniformLocation(p,u.name);}
 const na=gl.getProgramParameter(p,gl.ACTIVE_ATTRIBUTES);for(let i=0;i<na;i++){const a=gl.getActiveAttrib(p,i);A[a.name]=gl.getAttribLocation(p,a.name);}
 return{p,U,A};}

R.init=function(w,h){
 R.W=w;R.H=h;const cv=document.createElement('canvas');cv.width=w;cv.height=h;R.cv=cv;
 const gl=cv.getContext('webgl',{antialias:true,alpha:false,depth:true,stencil:false,powerPreference:'high-performance'})||cv.getContext('experimental-webgl');
 if(!gl)return false;R.gl=gl;
 R.P.mesh=mkProg(gl,VS_MESH,FS_MESH);R.P.sky=mkProg(gl,VS_SKY,FS_SKY);R.P.pt=mkProg(gl,VS_PT,FS_PT);R.P.bs=mkProg(gl,VS_BS,FS_BS);
 // قبة السماء
 const sp=[];const la=12,lo=20;const Pt=(i,j)=>{const t=i/la*PI,a=j/lo*TAU;return[Math.cos(a)*Math.sin(t),Math.cos(t),Math.sin(a)*Math.sin(t)];};
 for(let i=0;i<la;i++)for(let j=0;j<lo;j++){const a=Pt(i,j),b=Pt(i+1,j),c=Pt(i+1,j+1),d=Pt(i,j+1);sp.push(...a,...b,...c,...a,...c,...d);}
 R.sky={buf:gl.createBuffer(),n:sp.length/3};gl.bindBuffer(gl.ARRAY_BUFFER,R.sky.buf);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(sp),gl.STATIC_DRAW);
 R.ptBuf=gl.createBuffer();R.bsBuf=gl.createBuffer();
 gl.enable(gl.DEPTH_TEST);gl.enable(gl.CULL_FACE);gl.cullFace(gl.BACK);gl.frontFace(gl.CCW);
 gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);
 R.tex=[];{const ext=gl.getExtension('EXT_texture_filter_anisotropic');for(const src of TEXSRC){const t=gl.createTexture();gl.bindTexture(gl.TEXTURE_2D,t);gl.texImage2D(gl.TEXTURE_2D,0,gl.RGB,1,1,0,gl.RGB,gl.UNSIGNED_BYTE,new Uint8Array([128,128,128]));
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.LINEAR);
  const im=new Image();im.onload=()=>{gl.bindTexture(gl.TEXTURE_2D,t);gl.texImage2D(gl.TEXTURE_2D,0,gl.RGB,gl.RGB,gl.UNSIGNED_BYTE,im);gl.generateMipmap(gl.TEXTURE_2D);
   gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR_MIPMAP_LINEAR);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.REPEAT);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.REPEAT);if(ext)gl.texParameterf(gl.TEXTURE_2D,ext.TEXTURE_MAX_ANISOTROPY_EXT,8);};im.src=src;R.tex.push(t);}}
 R.curModel=M4.id();return true;};

R.begin=function(cam,E){ // cam: {x,y,z,tx,ty,tz,fov}
 const gl=R.gl,vp=R.vport||{x:0,y:0,w:R.W,h:R.H};gl.viewport(vp.x,R.H-vp.y-vp.h,vp.w,vp.h);if(R.vport){gl.enable(gl.SCISSOR_TEST);gl.scissor(vp.x,R.H-vp.y-vp.h,vp.w,vp.h);}else gl.disable(gl.SCISSOR_TEST);gl.clearColor(E.fogCol[0],E.fogCol[1],E.fogCol[2],1);
 gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.depthMask(true);gl.enable(gl.DEPTH_TEST);gl.disable(gl.BLEND);
 M4.persp(R.proj,cam.fov*PI/180,vp.w/vp.h,Math.max(cam.near||0.25,.22),1100);M4.look(R.view,cam.x,cam.y,cam.z,cam.tx,cam.ty,cam.tz);M4.mul(R.vpAbs,R.proj,R.view);
 R.org=[cam.x,cam.z];M4.look(R.view2,0,cam.y,0,cam.tx-cam.x,cam.ty,cam.tz-cam.z);M4.mul(R.vp,R.proj,R.view2);
 R.cam=[0,cam.y,0];R.camAbs=[cam.x,cam.y,cam.z];R.scale=R.H/(2*Math.tan(cam.fov*PI/360));R.env=E;R.calls=0;R.tris=0;
 // سماء
 const S=R.P.sky;gl.useProgram(S.p);gl.disable(gl.CULL_FACE);gl.depthMask(false);
 gl.uniformMatrix4fv(S.U.uVP,false,m32(R.vp));gl.uniform3fv(S.U.uCam,R.cam);gl.uniform3fv(S.U.uSkyT,E.skyT);gl.uniform3fv(S.U.uSkyH,E.skyH);
 gl.uniform3fv(S.U.uSunDir,E.sunDir);gl.uniform3fv(S.U.uSunCol,E.sunDisc);gl.uniform3fv(S.U.uFogCol,E.fogCol);gl.uniform3fv(S.U.uCloudCol,E.cloudCol);
 gl.uniform1f(S.U.uStars,E.stars);gl.uniform1f(S.U.uCloud,E.cloud);gl.uniform1f(S.U.uTime,E.time);gl.uniform1f(S.U.uSun,E.sunVis);gl.uniform1f(S.U.uHaze,E.haze);
 gl.bindBuffer(gl.ARRAY_BUFFER,R.sky.buf);gl.enableVertexAttribArray(S.A.aPos);gl.vertexAttribPointer(S.A.aPos,3,gl.FLOAT,false,0,0);
 gl.drawArrays(gl.TRIANGLES,0,R.sky.n);
 gl.depthMask(true);gl.enable(gl.CULL_FACE);
 // برنامج المجسمات
 const P=R.P.mesh;gl.useProgram(P.p);const U=P.U;
 gl.uniformMatrix4fv(U.uVP,false,m32(R.vp));gl.uniform3fv(U.uCam,R.cam);gl.uniform3f(U.uOff,((R.org[0]%8000)+8000)%8000,0,((R.org[1]%8000)+8000)%8000);gl.uniform3fv(U.uSunDir,E.sunDir);gl.uniform3fv(U.uSunCol,E.sunCol);
 gl.uniform3fv(U.uAmbT,E.ambT);gl.uniform3fv(U.uAmbG,E.ambG);gl.uniform3fv(U.uFogCol,E.fogCol);gl.uniform3fv(U.uSkyT,E.skyT);gl.uniform3fv(U.uSkyH,E.skyH);
 gl.uniform1f(U.uFogDen,E.fogDen);gl.uniform1f(U.uWet,E.wet);gl.uniform1f(U.uEmit,E.emit);gl.uniform1f(U.uSun,E.sunVis);gl.uniform1f(U.uAlpha,1);
 gl.uniform3fv(U.uSpotPos,E.spotPos?[E.spotPos[0]-R.org[0],E.spotPos[1],E.spotPos[2]-R.org[1]]:[0,-999,0]);gl.uniform3fv(U.uSpotDir,E.spotDir||[0,0,1]);gl.uniform1f(U.uSpotOn,E.spotOn||0);
 gl.enableVertexAttribArray(P.A.aPos);gl.enableVertexAttribArray(P.A.aNrm);gl.enableVertexAttribArray(P.A.aCol);gl.enableVertexAttribArray(P.A.aMat);
 for(let i=0;i<R.tex.length;i++){gl.activeTexture(gl.TEXTURE0+i);gl.bindTexture(gl.TEXTURE_2D,R.tex[i]);gl.uniform1i(U['uT'+i],i);}gl.activeTexture(gl.TEXTURE0);
 R.curModel=M4.id();gl.uniformMatrix4fv(U.uModel,false,m32(R.curModel));gl.uniform1f(U.uPass,0);
};
R.setPass=function(p){const gl=R.gl;gl.uniform1f(R.P.mesh.U.uPass,p);if(p){gl.enable(gl.BLEND);gl.depthMask(false);}else{gl.disable(gl.BLEND);gl.depthMask(true);gl.enable(gl.CULL_FACE);}};
const IDM=M4.id();
R.draw=function(m,model){if(!m||!m.buf||!m.n)return;const gl=R.gl,P=R.P.mesh;
 gl.bindBuffer(gl.ARRAY_BUFFER,m.buf);
 gl.vertexAttribPointer(P.A.aPos,3,gl.FLOAT,false,48,0);gl.vertexAttribPointer(P.A.aNrm,3,gl.FLOAT,false,48,12);
 gl.vertexAttribPointer(P.A.aCol,3,gl.FLOAT,false,48,24);gl.vertexAttribPointer(P.A.aMat,3,gl.FLOAT,false,48,36);
 const mm=model||IDM,og=m.org;for(let i=0;i<16;i++)_U32[i]=mm[i];_U32[12]=mm[12]+(og?og[0]:0)-R.org[0];_U32[14]=mm[14]+(og?og[1]:0)-R.org[1];
 gl.uniformMatrix4fv(P.U.uModel,false,_U32);gl.drawArrays(gl.TRIANGLES,0,m.n);R.calls++;R.tris+=m.n/3;};
R.setSpot=function(pos,dir,on){const gl=R.gl,U=R.P.mesh.U;gl.uniform3fv(U.uSpotPos,[pos[0]-R.org[0],pos[1],pos[2]-R.org[1]]);gl.uniform3fv(U.uSpotDir,dir);gl.uniform1f(U.uSpotOn,on);};
// خطوط/مثلثات ملونة بالألفا (ظلال، مطر): data = Float32Array [x,y,z,r,g,b,a]*n
R.drawBasic=function(data,n,mode,base){if(!n)return;const gl=R.gl,P=R.P.bs;base=base||R.org;gl.useProgram(P.p);gl.enable(gl.BLEND);gl.depthMask(false);gl.disable(gl.CULL_FACE);
 gl.uniformMatrix4fv(P.U.uVP,false,m32(R.vp));gl.uniform3f(P.U.uShift,base[0]-R.org[0],0,base[1]-R.org[1]);gl.bindBuffer(gl.ARRAY_BUFFER,R.bsBuf);gl.bufferData(gl.ARRAY_BUFFER,data.subarray(0,n*7),gl.DYNAMIC_DRAW);
 gl.enableVertexAttribArray(P.A.aP);gl.enableVertexAttribArray(P.A.aC);gl.vertexAttribPointer(P.A.aP,3,gl.FLOAT,false,28,0);gl.vertexAttribPointer(P.A.aC,4,gl.FLOAT,false,28,12);
 gl.drawArrays(mode,0,n);gl.depthMask(true);gl.enable(gl.CULL_FACE);gl.disable(gl.BLEND);
 // أعد تفعيل برنامج المجسمات
 gl.useProgram(R.P.mesh.p);const M=R.P.mesh;gl.enableVertexAttribArray(M.A.aPos);gl.enableVertexAttribArray(M.A.aNrm);gl.enableVertexAttribArray(M.A.aCol);gl.enableVertexAttribArray(M.A.aMat);};
// جسيمات: [x,y,z,size,r,g,b,a]*n
R.drawPoints=function(data,n,base){if(!n)return;const gl=R.gl,P=R.P.pt;base=base||R.org;gl.useProgram(P.p);gl.enable(gl.BLEND);gl.depthMask(false);
 gl.uniformMatrix4fv(P.U.uVP,false,m32(R.vp));gl.uniform3f(P.U.uShift,base[0]-R.org[0],0,base[1]-R.org[1]);gl.uniform1f(P.U.uScale,R.scale);gl.bindBuffer(gl.ARRAY_BUFFER,R.ptBuf);gl.bufferData(gl.ARRAY_BUFFER,data.subarray(0,n*8),gl.DYNAMIC_DRAW);
 gl.enableVertexAttribArray(P.A.aP);gl.enableVertexAttribArray(P.A.aC);gl.vertexAttribPointer(P.A.aP,4,gl.FLOAT,false,32,0);gl.vertexAttribPointer(P.A.aC,4,gl.FLOAT,false,32,16);
 gl.drawArrays(gl.POINTS,0,n);gl.depthMask(true);gl.disable(gl.BLEND);
 gl.useProgram(R.P.mesh.p);const M=R.P.mesh;gl.enableVertexAttribArray(M.A.aPos);gl.enableVertexAttribArray(M.A.aNrm);gl.enableVertexAttribArray(M.A.aCol);gl.enableVertexAttribArray(M.A.aMat);};

/* ================= الوقت والطقس والإضاءة ================= */
function v3mix(a,b,t){return[a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+(b[2]-a[2])*t];}
const SKY={nightT:col('#050a1c'),nightH:col('#0c1a34'),dawnT:col('#3a5686'),dawnH:col('#f0a070'),dayT:col('#2f78cf'),dayH:col('#a8cdee'),
 gray:col('#7a8590'),grayH:col('#aab2b8'),sandT:col('#b08a55'),sandH:col('#d3b07a')};
// W: {hour, cloud, rain, fog, sand, wet, time}
function computeEnv(W,E){
 E=E||{};const h=W.hour;const ang=(h-6)/12*PI;const el=Math.sin(ang);
 const sd=[Math.cos(ang)*0.8,Math.max(el,-0.3)+0.0,0.35];const l=Math.hypot(sd[0],sd[1],sd[2]);E.sunDir=[sd[0]/l,Math.abs(el)<0.0?0:sd[1]/l,sd[2]/l];
 if(el<0){E.sunDir=[-sd[0]/l*0,0.15,0.3];const k=Math.hypot(...E.sunDir);E.sunDir=[E.sunDir[0]/k,E.sunDir[1]/k,E.sunDir[2]/k];}
 const day=sstep(-0.05,0.35,el), twi=1-Math.abs(clamp(el*4,-1,1));
 let T=v3mix(SKY.nightT,SKY.dayT,day),H=v3mix(SKY.nightH,SKY.dayH,day);
 const tw=twi*sstep(-0.25,0.05,el)*(1-sstep(0.2,0.5,el));
 T=v3mix(T,SKY.dawnT,tw*0.8);H=v3mix(H,SKY.dawnH,tw*0.9);
 const over=Math.max(W.cloud*0.65,W.rain*0.9,W.fog*0.7);
 const gT=v3mix(shade(SKY.gray,0.25+0.75*day),shade(SKY.gray,0.1),0);
 T=v3mix(T,shade(SKY.gray,0.035+0.685*day),over);H=v3mix(H,shade(SKY.grayH,0.05+0.7*day),over);
 T=v3mix(T,shade(SKY.sandT,0.04+0.91*day),W.sand);H=v3mix(H,shade(SKY.sandH,0.05+0.9*day),W.sand);
 E.skyT=T;E.skyH=H;E.fogCol=v3mix(H,shade(H,0.9),0.3);
 const sunK=clamp(el*1.6+0.15,0,1)*(1-over*0.75)*(1-W.sand*0.7);
 E.sunVis=sunK*(el>-0.05?1:0);
 const warm=v3mix([1.25,1.05,0.85],[1.5,0.7,0.35],tw);E.sunCol=shade(warm,sunK*1.05);E.sunDisc=shade(warm,1);
 const moon=sstep(0.1,-0.25,el)*0.12*(1-over);E.sunCol=[E.sunCol[0]+moon*0.7,E.sunCol[1]+moon*0.8,E.sunCol[2]+moon];
 if(el<0.02){E.sunDir=[0.3,0.6,0.4];const k=Math.hypot(...E.sunDir);E.sunDir=E.sunDir.map(v=>v/k);}
 E.ambT=shade(v3mix([0.06,0.08,0.16],[0.62,0.70,0.85],day),1-over*0.15);E.ambT=v3mix(E.ambT,[E.ambT[0]*1.2,E.ambT[1]*0.95,E.ambT[2]*0.8],tw);
 E.ambG=shade(v3mix([0.03,0.035,0.05],[0.30,0.27,0.22],day),1);
 E.stars=sstep(0.0,-0.25,el)*(1-over);E.cloud=Math.max(W.cloud,W.rain*0.9,0.25*day);E.cloudCol=shade(v3mix([0.05,0.055,0.09],[1,1,1],day),1-over*0.45);
 E.cloudCol=v3mix(E.cloudCol,shade([0.45,0.4,0.3],0.08+0.92*day),W.sand*0.8);
 E.fogDen=0.0021+W.rain*0.0022+W.fog*0.014+W.sand*0.016;E.haze=clamp(0.35+W.fog+W.sand+W.rain*0.5,0,1);
 E.wet=W.wet;E.emit=lerp(0.25,2.6,1-day);E.time=W.time;E.dayK=day;E.night=1-day;return E;}

/* ---- مجسم مساعد: حلقات/عناصر عامة ---- */
function hexToRGB255(h){const n=parseInt(h.slice(1),16);return[(n>>16)&255,(n>>8)&255,n&255];}

/* ================= المرحلة 2: نماذج السيارات والشخصيات ================= */
function profAt(a,z){if(z<=a[0][0])return a[0][1];for(let i=0;i<a.length-1;i++){if(z<=a[i+1][0]){const t=(z-a[i][0])/((a[i+1][0]-a[i][0])||1);return lerp(a[i][1],a[i+1][1],t);}}return a[a.length-1][1];}
const ENG={ // طابع المحرك للصوت: f0 تردد الخمول, f1 تردد أقصى, w شكل الموجة, mix
 v4:{f0:38,f1:150,w:'sawtooth',n:4},v6:{f0:34,f1:170,w:'sawtooth',n:6},v8:{f0:26,f1:135,w:'sawtooth',n:8},
 sport:{f0:42,f1:290,w:'sawtooth',n:6},diesel:{f0:22,f1:90,w:'square',n:6},small:{f0:46,f1:190,w:'triangle',n:3}};
// المقاسات بالمتر. body=[z,y] من الخلف للأمام (الاتجاه الأمامي +z)
const CAR_TYPES={
 sedan:{ar:'سيدان',kind:'pass',L:4.75,W:1.84,gc:.16,wr:.33,tw:.21,zf:1.43,zr:-1.38,
  body:[[-2.375,.74],[-2.28,.90],[-1.75,.97],[-1.15,.98],[.82,.98],[1.35,.93],[2.05,.84],[2.375,.70]],
  cabin:{zb0:-1.42,zr0:-.88,zr1:.2,zf0:.86,roofY:1.45,wRoof:.66},doorZ:[.80,-.3],cpillar:true,trunk:true,hl:'sq',tl:'sq',
  st:{max:52,acc:5.8,br:9.5,mass:1400,fuel:55,cons:8,grip:1,eng:'v4',price:3500}},
 sport:{ar:'رياضية',kind:'pass',L:4.45,W:1.90,gc:.11,wr:.34,tw:.26,zf:1.38,zr:-1.32,
  body:[[-2.225,.70],[-2.12,.82],[-1.6,.90],[-.9,.92],[.45,.92],[.95,.80],[1.7,.66],[2.225,.52]],
  bw:[[-2.3,.86],[-1.5,1.03],[-.5,1.03],[.6,.98],[1.6,.94],[2.3,.9]],
  cabin:{zb0:-1.38,zr0:-.36,zr1:.10,zf0:.66,roofY:1.20,wRoof:.60},doorZ:[.58,-.62],spoiler:'wing',hl:'slit',tl:'bar',stripe:true,
  st:{max:70,acc:9.2,br:12,mass:1250,fuel:50,cons:12,grip:1.25,eng:'sport',price:11000}},
 caravan:{ar:'كرفان',kind:'pass',L:5.4,W:2.08,gc:.3,wr:.42,tw:.3,zf:1.7,zr:-1.6,
  body:[[-2.7,.62],[-2.6,.66],[-2.1,.68],[-.62,.68],[-.5,1.22],[.8,1.22],[1.3,1.18],[2.25,1.1],[2.7,1.0]],
  cabin:{zb0:-.62,zr0:-.5,zr1:.5,zf0:1.16,roofY:1.98,wRoof:.86},doorZ:[1.05,.0],rails:false,spare:false,hl:'sq',tl:'sq',
  st:{max:52,acc:5.8,br:9,mass:2900,fuel:110,cons:19,grip:1.02,eng:'v8',price:12500}},
 suv:{ar:'دفع رباعي',kind:'pass',L:4.85,W:1.95,gc:.25,wr:.39,tw:.27,zf:1.5,zr:-1.4,
  body:[[-2.425,1.00],[-2.34,1.08],[-1.9,1.10],[.7,1.10],[1.15,1.07],[2.0,1.02],[2.425,.92]],
  cabin:{zb0:-2.30,zr0:-2.18,zr1:.46,zf0:1.04,roofY:1.84,wRoof:.80},doorZ:[.95,-.45],rails:true,spare:true,hl:'sq',tl:'sq',
  st:{max:45,acc:4.6,br:9,mass:2100,fuel:80,cons:13,grip:1.05,eng:'v6',price:6500}},
 hatch:{ar:'هاتشباك',kind:'pass',L:3.95,W:1.72,gc:.15,wr:.29,tw:.19,zf:1.2,zr:-1.15,
  body:[[-1.975,.80],[-1.9,.93],[-1.0,.94],[.55,.94],[.95,.92],[1.5,.84],[1.975,.70]],
  cabin:{zb0:-1.88,zr0:-1.5,zr1:.18,zf0:.80,roofY:1.46,wRoof:.64},doorZ:[.72,-.22],hl:'sq',tl:'sq',
  st:{max:42,acc:4.8,br:9,mass:1000,fuel:40,cons:6.5,grip:.98,eng:'small',price:2200}},
 classic:{ar:'كلاسيكية',kind:'pass',L:5.2,W:1.95,gc:.22,wr:.36,tw:.2,zf:1.7,zr:-1.55,
  body:[[-2.6,.88],[-2.5,1.0],[-1.9,1.04],[-1.1,1.04],[.5,1.04],[1.0,1.02],[1.8,1.0],[2.5,.93],[2.6,.86]],
  bw:[[-2.7,.86],[-2.35,1.03],[-1.55,1.06],[-.8,1.0],[.6,1.0],[1.75,1.06],[2.35,1.02],[2.7,.88]],
  cabin:{zb0:-1.45,zr0:-.98,zr1:-.02,zf0:.62,roofY:1.53,wRoof:.74},doorZ:[.58,-.3],fins:true,chromeB:true,hl:'round',tl:'fin',whitewall:true,trunk:true,cpillar:true,
  st:{max:40,acc:4,br:7.5,mass:1700,fuel:70,cons:15,grip:.85,eng:'v8',price:8000}},
 van:{ar:'عائلية',kind:'pass',L:5.2,W:2.0,gc:.2,wr:.36,tw:.23,zf:1.7,zr:-1.65,
  body:[[-2.6,1.12],[-2.52,1.2],[1.2,1.2],[1.7,1.1],[2.2,1.0],[2.6,.9]],
  cabin:{zb0:-2.52,zr0:-2.46,zr1:1.0,zf0:1.78,roofY:2.06,wRoof:.86},doorZ:[1.65,.95],hl:'sq',tl:'sq',
  st:{max:38,acc:3.6,br:8,mass:2400,fuel:80,cons:11,grip:.92,eng:'v6',price:4800}},
 super:{ar:'نادرة',kind:'pass',L:4.5,W:2.06,gc:.1,wr:.35,tw:.3,zf:1.4,zr:-1.3,
  body:[[-2.25,.66],[-2.1,.82],[-1.2,.86],[-.2,.86],[.8,.77],[1.6,.57],[2.25,.40]],
  bw:[[-2.3,.9],[-1.4,1.05],[-.4,1.04],[.8,.96],[2.3,.88]],
  cabin:{zb0:-1.0,zr0:-.55,zr1:-.1,zf0:.98,roofY:1.10,wRoof:.70},doorZ:[.9,-.3],spoiler:'big',hl:'slit',tl:'bar',stripe:true,
  st:{max:88,acc:11.5,br:14,mass:1350,fuel:60,cons:17,grip:1.4,eng:'sport',price:35000}},
 pickup:{ar:'بيك أب',kind:'pickup',L:5.3,W:2.0,gc:.28,wr:.41,tw:.28,zf:1.7,zr:-1.55,
  body:[[-2.65,.90],[-.82,.92],[-.72,1.14],[.95,1.14],[1.4,1.10],[2.2,1.03],[2.65,.92]],
  cabin:{zb0:-.76,zr0:-.68,zr1:.42,zf0:1.02,roofY:1.86,wRoof:.82},doorZ:[.95,-.45],hl:'sq',tl:'sq',bed:true,
  st:{max:44,acc:4.2,br:8.5,mass:2300,fuel:90,cons:14,grip:1,eng:'v8',price:5600}},
 truck:{ar:'شاحنة',kind:'truck',L:8.2,W:2.5,gc:.5,wr:.52,tw:.3,
  st:{max:30,acc:2.5,br:7,mass:7500,fuel:200,cons:28,grip:.8,eng:'diesel',price:14000}},
 tanker:{ar:'صهريج',kind:'truck',tanker:true,L:8.2,W:2.5,gc:.5,wr:.52,tw:.3,
  st:{max:28,acc:2.2,br:6.5,mass:9000,fuel:200,cons:30,grip:.78,eng:'diesel',price:15500}},
 bus:{ar:'حافلة',kind:'bus',L:11,W:2.55,gc:.45,wr:.52,tw:.3,
  st:{max:28,acc:1.9,br:6,mass:11000,fuel:250,cons:32,grip:.75,eng:'diesel',price:20000}}
};
const CAR_COLORS={sedan:['#c8ccd2','#1d2b45','#7a1f1f','#e5e5e0','#2f4f3a','#3a3d44'],sport:['#d11f1f','#f2b01e','#1f5fbf','#e8e8e8','#111','#ff6a00'],
 caravan:['#e8e8e8','#c9c3b4','#2a2f33','#4a5a3c','#8a2b24'],suv:['#2a2f33','#c9c3b4','#4a5a3c','#8a2b24','#e8e8e8'],hatch:['#e0a31a','#3a86d6','#c43c3c','#e8e8e8','#5aa05a'],classic:['#2f6e63','#c2332b','#e8dcb4','#1a2a4f','#7a3f66'],
 van:['#e8e8e8','#8aa0b5','#b49a6a'],super:['#ff5a00','#111','#e8d200','#00a35a'],pickup:['#8a2b24','#2a4a7a','#d9d9d4','#4a5a3c','#caa24a'],
 truck:['#e8e8e8','#c2332b','#2a5aa0'],tanker:['#cfd4d8'],bus:['#f0f0ec','#d6c01c','#2a6aa8']};

const CAR_CACHE={};
function getCarModel(type,paint,variant){const k=type+'|'+paint+'|'+(variant||'');if(CAR_CACHE[k])return CAR_CACHE[k];return CAR_CACHE[k]=buildCar(type,paint,variant);}

function wheelMesh(r,w,rim,white){const mb=new MB(),gl=R.gl;const tire=white?'#d8d8d0':'#161618';
 mb.cyl('x',0,0,0,r,w,16,'#161618',MAT.rubber,'#101012');
 if(white){mb.cyl('x',0,0,0,r*.9,w+.004,16,'#dcdcd2',MAT.flat,false);mb.cyl('x',0,0,0,r*.78,w+.008,16,'#161618',MAT.rubber,false);}
 mb.cyl('x',0,0,0,r*.64,w+.012,12,rim,MAT.chrome,rim);
 mb.cyl('x',0,0,0,r*.22,w+.03,8,'#8a8d92',MAT.chrome,'#6a6d72');
 for(const sx of[-1,1])for(let k=0;k<5;k++){M4.rotX(_T1,k/5*TAU);mb.setT(_T1);mb.box(sx*(w/2+.008),r*.38,0,.01,r*.46,r*.1,'#20242a',MAT.flat);}
 mb.clearT();return mb.finish(gl);}
const WH_CACHE={};
function getWheel(r,w,rim,white){const k=[r,w,rim,white].join('|');return WH_CACHE[k]||(WH_CACHE[k]=wheelMesh(r,w,rim,white));}

function buildCar(type,paint,variant){
 const T=CAR_TYPES[type];const gl=R.gl;const wreck=variant==='wreck',taxi=variant==='taxi';
 if(wreck)paint=['#6b4a38','#5a5648','#7a3f2a','#4f5560'][hash2(paint.length,type.length,3)&3];
 if(taxi)paint='#f2c200';
 const M={type,T,paint,variant,st:T.st,wheels:[],parts:{}};
 if(T.kind==='pass'||T.kind==='pickup')buildPass(M,T,paint,wreck,taxi);
 else if(T.kind==='truck')buildTruck(M,T,paint);
 else buildBus(M,T,paint);
 return M;}

function buildPass(M,T,paint,wreck,taxi){
 const mb=new MB(),gl=R.gl;const P=col(paint),glassC=wreck?col('#55676f'):col('#4d6c80'),dark=col('#101013'),chromeC=col('#cfd2d6'),plastic=col('#1b1c20');
 const hw=T.W/2,zF=T.L/2,zRr=-T.L/2;
 const widthAt=z=>{let w=hw;if(T.bw)w*=profAt(T.bw,z);const e=Math.abs(z)-(T.L/2-.38);if(e>0)w*=1-.22*Math.min(1,e/.38);return w;};
 const beltAt=z=>profAt(T.body,z);
 const sideX=(z,y)=>{const w=widthAt(z),b=beltAt(z);return w*(1-.1*clamp((y-T.gc)/Math.max(.2,b-T.gc),0,1.2));};
 // ===== الهيكل السفلي =====
 const bz=T.body.map(a=>a[0]).concat([T.cabin.zb0,T.cabin.zf0]).sort((a,b)=>a-b).filter((v,i,a)=>i===0||Math.abs(v-a[i-1])>1e-4);
 const st=bz.map(z=>[z,profAt(T.body,z)]).map(([z,y])=>{const w=widthAt(z);let yb=T.gc;const e=Math.abs(z)-(T.L/2-.4);if(e>0)yb=T.gc+.2*Math.min(1,e/.4);return{z,y0:yb,y1:y,w0:w,w1:w*.9};});
 mb.loft(st,{top:P,side:P,bot:dark,tm:MAT.paint,sm:MAT.paint,capR:P,capF:P,noTop:i=>st[i].z>=T.cabin.zb0-1e-4&&st[i+1].z<=T.cabin.zf0+1e-4});
 // ===== المقصورة =====
 const c=T.cabin,wb=z=>widthAt(z)*.9-.015,glassM=MAT.pane;
 const cst=[{z:c.zb0,y0:beltAt(c.zb0),y1:beltAt(c.zb0),w0:wb(c.zb0),w1:wb(c.zb0)},{z:c.zr0,y0:beltAt(c.zr0),y1:c.roofY,w0:wb(c.zr0),w1:c.wRoof},
  {z:c.zr1,y0:beltAt(c.zr1),y1:c.roofY,w0:wb(c.zr1),w1:c.wRoof},{z:c.zf0,y0:beltAt(c.zf0),y1:beltAt(c.zf0),w0:wb(c.zf0),w1:wb(c.zf0)}];
 const roofP=wreck?mixc(P,col('#3a2a20'),.4):P;
 mb.loft(cst,{seg:i=>i===0?{top:glassC,tm:glassM,side:T.cpillar?P:glassC,sm:T.cpillar?MAT.paint:glassM}:i===1?{top:roofP,tm:MAT.paint,side:glassC,sm:glassM}:{top:glassC,tm:glassM,side:glassC,sm:glassM},bot:dark});
 // أعمدة
 const xs=(y,zz)=>{const b=beltAt(zz);const t=clamp((y-b)/(c.roofY-b),0,1);return lerp(wb(zz),c.wRoof,t);};
 for(const s of[-1,1]){
  const A=(z,y)=>[s*(xs(y,c.zf0)+.007),y,z];
  mb.quad(A(c.zf0+.01,beltAt(c.zf0)),A(c.zr1,c.roofY),A(c.zr1-.1,c.roofY),A(c.zf0-.14,beltAt(c.zf0)),P,MAT.paint,[0,1,0]);
  const zB=lerp(c.zr0,c.zr1,.5)*.6+T.doorZ[1]*.4;const bz=Math.min(c.zr1-.12,Math.max(c.zr0+.1,zB));
  if(T.kind==='pass'&&!T.noB){const Bq=(z,y)=>[s*(xs(y,bz)+.007),y,z];mb.quad(Bq(bz-.045,beltAt(bz)),Bq(bz+.045,beltAt(bz)),Bq(bz+.045,c.roofY-.01),Bq(bz-.045,c.roofY-.01),P,MAT.paint,[0,1,0]);}
  if(T.cpillar){const C=(z,y)=>[s*(xs(y,c.zb0)+.007),y,z];mb.quad(C(c.zb0-.01,beltAt(c.zb0)),C(c.zr0,c.roofY),C(c.zr0+.16,c.roofY),C(c.zb0+.3,beltAt(c.zb0)),P,MAT.paint,[0,1,0]);}
  // خطوط الأبواب
  for(const dz of[T.doorZ[0],T.doorZ[1]]){const yb=T.gc+.2,yt=beltAt(dz)-.02;mb.quad([s*(sideX(dz,yb)+.004),yb,dz-.012],[s*(sideX(dz,yb)+.004),yb,dz+.012],[s*(sideX(dz,yt)+.004),yt,dz+.012],[s*(sideX(dz,yt)+.004),yt,dz-.012],dark,MAT.flat,[0,1,0]);}
  // مقبض باب
  mb.box(s*(sideX(T.doorZ[1]+.22,beltAt(T.doorZ[1])-.1)+.012),beltAt(T.doorZ[1])-.1,T.doorZ[1]+.22,.025,.03,.16,chromeC,MAT.chrome);
  // مرآة
  const mz=c.zf0-.1,mx=s*(widthAt(mz)*.92+.1);mb.box(s*(widthAt(mz)*.9+.02),beltAt(mz)+.1,mz,.1,.025,.04,dark,MAT.flat);
  mb.box(mx,beltAt(mz)+.13,mz,.07,.1,.17,paint===undefined?P:(taxi?P:P),MAT.paint);
  // عتبات سفلية
  mb.box(s*(sideX(0,T.gc+.06)+.005),T.gc+.06,(T.doorZ[0]+T.doorZ[1])/2,.03,.1,Math.abs(T.doorZ[0]-T.doorZ[1])+.2,plastic,MAT.flat);
 }
 // ===== الواجهة الأمامية والخلفية =====
 const noseY=T.body[T.body.length-1][1],tailY=T.body[0][1],xh=widthAt(zF-.05)*.66;
 const bumC=T.chromeB?chromeC:plastic,bumM=T.chromeB?MAT.chrome:MAT.flat;
 mb.box(0,T.gc+.13,zF-.03,widthAt(zF-.12)*1.9,.2,.12,bumC,bumM);mb.box(0,T.gc+.13,zRr+.03,widthAt(zRr+.12)*1.9,.2,.12,bumC,bumM);
 mb.box(0,noseY-.17,zF+.004,xh*1.0,.15,.03,dark,MAT.flat);for(let i=0;i<3;i++)mb.box(0,noseY-.2+i*.045,zF+.012,xh*.96,.012,.012,chromeC,MAT.chrome);
 mb.box(0,T.gc+.32,zF+.01,.5,.12,.012,'#e9e9e2',MAT.flat);mb.box(0,T.gc+.32,zRr-.01,.5,.12,.012,'#e9e9e2',MAT.flat);
 for(const s of[-1,1]){
  if(T.hl==='round'){mb.cyl('z',s*xh*.95,noseY-.1,zF+.01,.115,.05,12,chromeC,MAT.chrome,chromeC);mb.cyl('z',s*xh*.95,noseY-.1,zF+.03,.085,.02,12,'#fff4cc',MAT.light,'#fff4cc');}
  else if(T.hl==='slit'){mb.box(s*xh*.85,noseY-.07,zF+.004,.46,.055,.03,dark,MAT.flat);mb.box(s*xh*.85,noseY-.07,zF+.02,.4,.035,.012,'#f4f6ff',MAT.light);}
  else{mb.box(s*xh*.88,noseY-.1,zF+.004,.4,.11,.04,dark,MAT.flat);mb.box(s*xh*.88,noseY-.1,zF+.025,.34,.075,.012,'#f7f4e6',MAT.light);}
  if(T.tl==='bar'){mb.box(s*xh*.8,tailY-.08,zRr-.004,.5,.06,.03,'#ff2020',MAT.tail);}
  else if(T.tl==='fin'){mb.box(s*xh*.95,tailY-.15,zRr-.004,.2,.2,.03,'#d02020',MAT.tail);mb.cyl('z',s*xh*.95,tailY-.15,zRr-.02,.07,.02,10,'#ff3a2a',MAT.tail,'#ff3a2a');}
  else mb.box(s*xh*.86,tailY-.1,zRr-.004,.36,.12,.03,'#e22222',MAT.tail);
  mb.cyl('z',s*.42,T.gc+.07,zRr-.07,.04,.16,8,chromeC,MAT.chrome,'#222');
 }
 if(taxi){mb.box(0,c.roofY+.09,(c.zr0+c.zr1)/2,.5,.16,.22,'#f6f6e8',[.3,.8,0]);mb.box(0,c.roofY+.02,(c.zr0+c.zr1)/2,.45,.04,.2,dark,MAT.flat);}
 // ===== تفاصيل حسب النوع =====
 if(T.rails){for(const s of[-1,1]){mb.box(s*(c.wRoof-.1),c.roofY+.045,(c.zr0+c.zr1)/2,.04,.04,c.zr1-c.zr0-.2,'#222',MAT.flat);for(const z of[c.zr0+.25,c.zr1-.25])mb.box(s*(c.wRoof-.1),c.roofY+.02,z,.04,.05,.05,'#222',MAT.flat);}}
 if(T.spare){mb.cyl('z',0,T.gc+.78,zRr-.1,.36,.2,14,'#18181b',MAT.rubber,'#222');mb.cyl('z',0,T.gc+.78,zRr-.2,.2,.02,10,'#8a8d92',MAT.chrome,'#8a8d92');}
 if(T.stripe){for(const s of[-.18,.18]){const hz0=c.zf0+.08,hz1=zF-.12;const q=(z)=>[s,beltAt(z)+.03,z];mb.quad(q(hz0),[s+.12,beltAt(hz0)+.03,hz0],[s+.12,beltAt(hz1)+.03,hz1],q(hz1),'#f0f0f0',MAT.flat,[0,5,0]);}}
 if(T.spoiler==='wing'||T.spoiler==='big'){const big=T.spoiler==='big',wy=tailY+(big?.34:.2),wz=zRr+(big?.5:.3);
  mb.box(0,wy,wz,T.W*.86,.04,big?.42:.3,'#15161a',MAT.paint);for(const s of[-1,1]){mb.box(s*T.W*.3,wy-.1,wz,.04,.2,.14,'#15161a',MAT.flat);mb.box(s*T.W*.43,wy+.04,wz,.03,.12,big?.42:.3,'#15161a',MAT.flat);}}
 if(T.fenders){for(const z of[T.zf,T.zr])for(const s of[-1,1]){mb.sphere(s*(widthAt(z)*.93),T.gc+.5,z,.14,.34,.62,5,8,P,MAT.paint);}}
 if(T.fins){for(const s of[-1,1]){mb.box(s*(widthAt(zRr+.5)*.88),tailY+.1,zRr+.45,.05,.2,.7,P,MAT.paint);}}
 if(T.chromeB){for(const s of[-1,1])mb.box(s*(sideX(0,.62)+.01),.62,0,.012,.025,T.L*.7,chromeC,MAT.chrome);}
 if(T.kind==='pass'&&!T.bed){ // غطاء الوقود
  mb.cyl('x',-(sideX(c.zb0-.1,beltAt(c.zb0)-.1)+.01),beltAt(c.zb0)-.12,c.zb0-.2,.055,.015,8,chromeC,MAT.chrome,chromeC);}
 M.fuelPos=[-hw-.1,beltAt(c.zb0)-.12,c.zb0-.2];
 // ===== حجرة المحرك =====
 const bay=new MB(),bz0=c.zf0+.14,bz1=zF-.28,bm=(bz0+bz1)/2;
 const bst=[bz0,bm,bz1].map(z=>({z,y0:beltAt(z)-.02,y1:beltAt(z)+.004,w0:widthAt(z)*.8,w1:widthAt(z)*.8}));
 bay.loft(bst,{top:'#121214',side:'#121214',bot:'#121214',tm:MAT.flat,sm:MAT.flat});
 const ey=beltAt(bm)+.12;bay.box(0,ey,bm,.62,.2,.55,'#5d636b',MAT.metal);bay.box(0,ey+.12,bm,.3,.05,.3,'#2a2d33',MAT.flat);
 bay.box(-.2,ey+.02,bz1-.1,.12,.1,.12,'#c2392b',MAT.flat); // خزان ماء
 for(const s of[-1,1])bay.box(s*.32,ey-.04,bz0+.18,.14,.12,.5,'#3a3f46',MAT.metal);
 bay.box(.32,beltAt(bz1)+.05,bz1-.3,.01,.01,.01,'#000',MAT.flat);
 M.bay=bay.finish(gl);
 const bat=new MB();bat.box(0,0,0,.24,.18,.17,'#1a2330',MAT.flat);bat.box(-.07,.11,0,.04,.035,.04,'#c0392b',MAT.flat);bat.box(.07,.11,0,.04,.035,.04,'#222',MAT.flat);
 M.battery=bat.finish(gl);M.batPos=[.34,beltAt(bz1-.25)+.12,bz1-.3];
 // ===== أجزاء متحركة =====
 const hz=c.zf0+.04,hy=beltAt(hz)+.012;
 { const h=new MB();h.setT(M4.trans(_T1,0,-hy,-hz));
   const hs=[hz,lerp(hz,zF,.5),zF-.01].map(z=>({z,y0:beltAt(z)-.01,y1:beltAt(z)+.016,w0:widthAt(z)*.92,w1:widthAt(z)*.87}));
   h.loft(hs,{top:P,side:P,bot:'#26272b',tm:MAT.paint,sm:MAT.paint,capF:P});
   if(T.stripe)for(const s of[-.18,.18]){const q=z=>[s,beltAt(z)+.032,z];h.quad(q(hz),[s+.12,beltAt(hz)+.032,hz],[s+.12,beltAt(zF-.1)+.032,zF-.1],q(zF-.1),'#f0f0f0',MAT.flat,[0,5,0]);}
   M.parts.hood={mesh:h.finish(gl),hinge:[0,hy,hz],axis:'x',open:-1.12};
   M.hoodPos=[0,beltAt(zF)+.2,zF+.9]; }
 if(T.trunk){const tz=c.zb0-.03,ty=beltAt(tz)+.012;const t=new MB();t.setT(M4.trans(_T1,0,-ty,-tz));
   const ts=[tz,lerp(tz,zRr,.5),zRr+.01].map(z=>({z,y0:beltAt(z)-.01,y1:beltAt(z)+.016,w0:widthAt(z)*.92,w1:widthAt(z)*.87}));
   t.loft(ts,{top:P,side:P,bot:'#26272b',tm:MAT.paint,sm:MAT.paint,capF:P});
   M.parts.trunk={mesh:t.finish(gl),hinge:[0,ty,tz],axis:'x',open:1.0};}
 M.trunkPos=[0,.8,zRr-1.0];
 { // باب السائق (جهة +x)
   const zdf=T.doorZ[0],zdr=T.doorZ[1],hx=sideX(zdf,T.gc+.2)+.012,d=new MB();d.setT(M4.trans(_T1,-hx,0,-zdf));
   const yb=T.gc+.18;const xo=(z,y)=>sideX(z,y)+.012;
   const yt1=beltAt(zdf)-.005,yt2=beltAt(zdr)-.005;
   d.quad([xo(zdf,yb),yb,zdf],[xo(zdr,yb),yb,zdr],[xo(zdr,yt2),yt2,zdr],[xo(zdf,yt1),yt1,zdf],P,MAT.paint,[0,1,0]);
   d.quad([xo(zdf,yb)-.06,yb,zdf],[xo(zdr,yb)-.06,yb,zdr],[xo(zdr,yt2)-.06,yt2,zdr],[xo(zdf,yt1)-.06,yt1,zdf],'#2a2c31',MAT.flat,[0,1,0]);
   d.quad([xo(zdf,yb)-.06,yb,zdf],[xo(zdf,yb),yb,zdf],[xo(zdf,yt1),yt1,zdf],[xo(zdf,yt1)-.06,yt1,zdf],'#222',MAT.flat,[0,1,0]);
   const bzB=zdr,yTop=c.roofY-.05;const zAt=y=>{const b=beltAt(c.zf0);return c.zf0+(c.zr1-c.zf0)*clamp((y-b)/(c.roofY-b),0,1);};
   const gx=(z,y)=>xs(y,c.zf0)+.007;
   const g0=beltAt(zdf)+.0;
   d.quad([gx(0,g0),g0,Math.min(zdf,c.zf0-.08)],[gx(0,g0),g0,bzB],[gx(0,yTop),yTop,bzB],[gx(0,yTop),yTop,zAt(yTop)-.1],glassC,glassM,[0,1,0]);
   d.box(sideX(0,g0)+.0,g0+.01,bzB,.02,.03,.03,'#000',MAT.flat);
   d.box(xo(zdr+.2,yt2-.1)+.012,yt2-.1,zdr+.2,.03,.03,.16,chromeC,MAT.chrome);
   M.parts.door={mesh:d.finish(gl),hinge:[hx,0,zdf],axis:'y',open:-1.0};
   M.doorPos=[hw+.9,.5,(zdf+zdr)/2];M.seatPos=[.38,.55,(c.zf0+c.zr1)/2-.05];}
 // ===== صندوق البيك أب =====
 if(T.bed){const bm=new MB(),bz0=-2.6,bz1=-.84,by=.90;
   bm.box(0,by+.02,(bz0+bz1)/2,T.W*.9,.03,bz1-bz0,'#25262a',MAT.flat);
   for(const s of[-1,1]){bm.box(s*(hw-.05),by+.2,(bz0+bz1)/2,.09,.4,bz1-bz0+.06,P,MAT.paint);bm.box(s*(hw-.12),by+.42,(bz0+bz1)/2,.13,.03,bz1-bz0+.06,'#222',MAT.flat);}
   bm.box(0,by+.2,bz1-.02,T.W*.9,.4,.07,P,MAT.paint);
   for(const s of[-1,1])bm.box(s*(hw-.3),by+.1,-1.35,.34,.2,.85,P,MAT.paint);
   M.bedMesh=bm.finish(gl);
   const tg=new MB();tg.setT(M4.trans(_T1,0,-by,-(zRr+.04)));tg.box(0,by+.2,zRr+.04,T.W*.9,.4,.07,P,MAT.paint);tg.box(0,by+.42,zRr+.04,T.W*.9,.03,.09,'#222',MAT.flat);
   M.parts.trunk={mesh:tg.finish(gl),hinge:[0,by,zRr+.04],axis:'x',open:-1.5};M.trunkPos=[0,.9,zRr-1.0];}
 M.body=mb.finish(gl,.6);
 buildInteriorPass(M,T,{widthAt,beltAt,wb,P,paint});
 // ===== العجلات =====
 const rim=T.whitewall?'#d4d6d8':(T.type==='sport'||T.type==='super'?'#b9bcc2':'#9ea2a8');
 const wm=getWheel(T.wr,T.tw,wreck?'#4a3a30':rim,!!T.whitewall);
 for(const[z,steer]of[[T.zf,true],[T.zr,false]])for(const s of[-1,1]){
  const w=widthAt(z);const x=s*(w*.985-T.tw/2+.035);
  M.wheels.push({x,y:T.wr,z,steer,side:s,mesh:wm,r:T.wr});
  const arch=new MB();arch.cyl('x',0,0,0,T.wr*1.16,.03,14,'#09090b',MAT.flat,'#09090b');
  if(!M.archMesh)M.archMesh=arch.finish(gl);
  M.arches=M.arches||[];M.arches.push({x:s*(sideX(z,T.wr)+.014),y:T.wr,z});}
 M.dims={L:T.L,W:T.W,H:T.cabin.roofY,hw,zF,zRr,wheelbase:T.zf-T.zr,frontZ:T.zf,rearZ:T.zr,headY:noseY-.1,headX:xh,wr:T.wr};
 M.headPos=[0,noseY-.1,zF];
}
function buildTruck(M,T,paint){
 const mb=new MB(),gl=R.gl,P=col(paint),dark=col('#141416'),glassC=col('#0a1218'),chromeC=col('#cfd2d6');const W=T.W,hw=W/2;
 const wst=[[3.0,true,false],[-1.6,false,true],[-3.05,false,true]];
 mb.box(0,.72,-.3,W*.62,.32,T.L-.4,'#1a1a1d',MAT.flat); // الشاسيه
 // الكابينة
 const cabCol=M.type==='tanker'?col('#d9d9d2'):mixc(P,col('#ffffff'),.0);
 const zc0=2.15,zc1=3.9;
 mb.box(0,1.75,(zc0+zc1)/2,W*.96,1.9,zc1-zc0,cabCol,MAT.paint,.94);
 mb.box(0,.95,zc1+.02,W*.94,.5,.1,dark,MAT.flat); // الصدام
 mb.box(0,1.5,zc1+.01,W*.7,.7,.06,'#222',MAT.flat);for(let i=0;i<5;i++)mb.box(0,1.28+i*.12,zc1+.045,W*.66,.03,.02,chromeC,MAT.chrome);
 // الزجاج الأمامي
 mb.quad([-W*.44,2.1,zc1+.015],[W*.44,2.1,zc1+.015],[W*.41,2.62,zc1-.15],[-W*.41,2.62,zc1-.15],glassC,MAT.pane,[0,1.7,zc1-3]);
 for(const s of[-1,1]){const x=s*(hw*.96*.97+.005);mb.quad([x,2.0,zc1-.2],[x,2.0,zc1-1.3],[x,2.6,zc1-1.25],[x,2.6,zc1-.25],glassC,MAT.pane,[0,1.7,zc1-1]);
  mb.box(s*(hw+.12),2.1,zc1-.1,.1,.35,.16,'#111',MAT.flat);mb.box(s*(hw*.97+.02),1.35,zc1-.8,.03,.04,.2,chromeC,MAT.chrome);
  mb.box(s*(hw*.97+.003),1.45,zc1-.8,.02,.03,.03,'#000',MAT.flat);
  mb.box(s*(.8),1.0,zc1-.1,.45,.14,.04,'#f7f4e6',MAT.light);mb.box(s*(W*.37),1.0,zc1+.05,.3,.18,.05,'#f7f4e6',MAT.light);}
 mb.box(0,2.92,zc0+.2,W*.7,.18,.9,cabCol,MAT.paint); // معزز الهواء
 // الحمولة
 if(M.type==='tanker'){mb.cyl('z',0,2.25,-1.1,1.18,6.0,18,'#c9ced2',[.7,0,0],'#a8adb2');for(const z of[-3.2,-1.1,1.0])mb.box(0,2.25,z,W*.9,.06,.12,'#555',MAT.flat);
  mb.box(0,3.5,-1.1,.7,.12,.7,'#888',MAT.flat);mb.box(0,1.6,-4.15,.2,.4,.2,'#222',MAT.flat);}
 else{const bc=hash2(paint.length,7,1)&1?col('#e9ebe8'):P;
  mb.box(0,2.35,-1.1,W*.98,2.7,6.2,bc,MAT.paint);mb.box(0,1.0,-1.1,W*.9,.14,6.2,'#222',MAT.flat);
  mb.box(0,2.35,-4.21,W*.9,2.4,.02,'#bfc3c0',MAT.flat);mb.box(0,2.35,-4.215,.03,2.4,.02,'#333',MAT.flat);
  for(const s of[-1,1])mb.box(s*(hw*.98+.005),2.6,-1.1,.01,1.2,3.5,mixc(bc,col('#000'),.12),MAT.flat);}
 // اللمبات الخلفية
 for(const s of[-1,1]){mb.box(s*.95,1.05,-4.2,.3,.14,.04,'#e02222',MAT.tail);mb.cyl('y',s*.9,2.1,3.0,.06,1.8,8,chromeC,MAT.chrome,chromeC);}
 M.body=mb.finish(gl,.6);
 const wm=getWheel(T.wr,T.tw,'#a0a4aa',false);
 for(const[z,steer,dual]of wst)for(const s of[-1,1]){const x=s*(hw-.28);
  M.wheels.push({x,y:T.wr,z,steer,side:s,mesh:wm,r:T.wr});if(dual)M.wheels.push({x:s*(hw-.28-.34),y:T.wr,z,steer:false,side:s,mesh:wm,r:T.wr});}
 const arch=new MB();arch.cyl('x',0,0,0,T.wr*1.18,.03,14,'#09090b',MAT.flat,'#09090b');M.archMesh=arch.finish(gl);M.arches=[];
 // باب السائق
 const d=new MB();const hx=hw*.96*.97+.004,hz=zc1-.2;d.setT(M4.trans(_T1,-hx,0,-hz));
 d.quad([hx,.85,hz],[hx,.85,hz-1.1],[hx,2.6,hz-1.1],[hx,2.6,hz],cabCol,MAT.paint,[0,1,0]);d.quad([hx-.08,.85,hz],[hx-.08,.85,hz-1.1],[hx-.08,2.6,hz-1.1],[hx-.08,2.6,hz],'#2a2c31',MAT.flat,[0,1,0]);
 M.parts.door={mesh:d.finish(gl),hinge:[hx,0,hz],axis:'y',open:-1.0};M.doorPos=[hw+.9,.5,zc1-.7];M.seatPos=[.55,1.3,zc1-.7];
 const h=new MB();M.parts.hood=null;M.hoodPos=[0,1.5,zc1+1.0];M.trunkPos=[0,1.2,-5.2];M.fuelPos=[-hw-.1,1.0,1.5];
 const bay=new MB();bay.box(0,1.6,2.5,.8,.6,.8,'#444',MAT.metal);M.bay=bay.finish(gl);
 const bt=new MB();bt.box(0,0,0,.4,.25,.25,'#1a2330',MAT.flat);M.battery=bt.finish(gl);M.batPos=[hw*.4,.9,2.0];
 buildInteriorTruck(M,T);
 M.dims={L:T.L,W,H:3.6,hw,zF:T.L/2,zRr:-T.L/2,wheelbase:4.6,frontZ:3.0,rearZ:-2.3,headY:1.0,headX:.8,wr:T.wr};M.headPos=[0,1.0,4.0];M.dims.zF=4.0;M.dims.zRr=-4.2;M.dims.L=8.2;
}
function buildBus(M,T,paint){
 const mb=new MB(),gl=R.gl,P=col(paint),dark=col('#101013'),glassC=col('#0c141b'),chromeC=col('#cfd2d6');const W=T.W,hw=W/2,L=T.L;
 mb.box(0,1.05,0,W*.96,.6,L,'#222',MAT.flat);
 mb.box(0,2.35,0,W,2.2,L,P,MAT.paint,.96);
 mb.box(0,2.35,0,W*.995,.12,L*.9,mixc(P,col('#000'),.5),MAT.flat); // خط
 for(const s of[-1,1]){const x=s*(hw*.975+.005);for(let i=0;i<7;i++){const z=-L/2+1.4+i*1.2;mb.quad([x,1.95,z],[x,1.95,z+1.0],[x,2.85,z+1.0],[x,2.85,z],glassC,MAT.pane,[0,2,z]);}}
 const zf=L/2;mb.quad([-hw*.9,1.7,zf+.005],[hw*.9,1.7,zf+.005],[hw*.9,3.0,zf+.005],[-hw*.9,3.0,zf+.005],glassC,MAT.pane,[0,2,zf-3]);
 mb.box(0,3.0,zf-.02,W*.55,.2,.1,'#111',MAT.flat);mb.box(0,3.0,zf-.01,W*.5,.12,.02,'#ffbd2e',[.2,.9,0]);
 for(const s of[-1,1]){mb.box(s*hw*.75,1.2,zf+.01,.35,.18,.05,'#f7f4e6',MAT.light);mb.box(s*hw*.75,1.2,-zf-.01,.35,.18,.05,'#e02222',MAT.tail);mb.box(s*(hw+.12),2.7,zf-.4,.1,.4,.16,'#111',MAT.flat);}
 mb.box(0,3.5,0,W*.6,.25,L*.35,'#d8d8d4',MAT.paint);mb.box(0,1.05,zf,W*.98,.4,.14,'#222',MAT.flat);mb.box(0,1.05,-zf,W*.98,.4,.14,'#222',MAT.flat);
 mb.box(0,1.9,zf+.008,.5,.12,.01,'#e9e9e2',MAT.flat);
 M.body=mb.finish(gl,.6);
 const wm=getWheel(T.wr,T.tw,'#9ea2a8',false);
 for(const[z,steer]of[[3.6,true],[-3.2,false]])for(const s of[-1,1])M.wheels.push({x:s*(hw-.3),y:T.wr,z,steer,side:s,mesh:wm,r:T.wr});
 const arch=new MB();arch.cyl('x',0,0,0,T.wr*1.2,.03,14,'#09090b',MAT.flat,'#09090b');M.archMesh=arch.finish(gl);M.arches=[];
 const d=new MB();d.setT(M4.trans(_T1,0,0,0));d.box(0,0,0,.01,.01,.01,'#000',MAT.flat);M.parts.door={mesh:d.finish(gl),hinge:[hw,0,3.8],axis:'y',open:-1};M.doorPos=[hw+.9,.5,3.5];M.seatPos=[.6,1.8,3.9];
 M.parts.hood=null;M.hoodPos=[0,1.5,zf+1.0];M.trunkPos=[0,1.2,-zf-1];M.fuelPos=[-hw-.1,1.2,0];
 const bay=new MB();bay.box(0,1.6,zf-.5,.8,.6,.6,'#444',MAT.metal);M.bay=bay.finish(gl);
 const bt=new MB();bt.box(0,0,0,.4,.25,.25,'#1a2330',MAT.flat);M.battery=bt.finish(gl);M.batPos=[hw*.4,.9,3.0];
 buildInteriorBus(M,T);
 M.dims={L,W,H:3.6,hw,zF:L/2,zRr:-L/2,wheelbase:6.8,frontZ:3.6,rearZ:-3.2,headY:1.2,headX:.9,wr:T.wr};M.headPos=[0,1.2,L/2];
}

/* ================= الشخصيات ================= */
const WALKER_CACHE={};
function getWalker(shirt,pants,skin,hair){const k=[shirt,pants,skin,hair].join();if(WALKER_CACHE[k])return WALKER_CACHE[k];const gl=R.gl;
 const t=new MB();t.box(0,1.12,0,.44,.62,.24,shirt,MAT.flat);t.box(0,.8,0,.4,.1,.22,pants,MAT.flat);t.sphere(0,1.56,0,.12,.14,.12,6,8,skin,MAT.flat);t.sphere(0,1.6,-.015,.125,.12,.125,5,8,hair,MAT.flat);
 t.box(0,1.74-.12,.1,.04,.03,.02,skin,MAT.flat);
 const arm=new MB();arm.box(0,-.27,0,.1,.56,.1,shirt,MAT.flat);arm.box(0,-.58,0,.09,.12,.09,skin,MAT.flat);
 const leg=new MB();leg.box(0,-.4,0,.17,.8,.17,pants,MAT.flat);leg.box(0,-.84,.04,.17,.08,.26,'#2a2a2e',MAT.flat);
 return WALKER_CACHE[k]={torso:t.finish(gl),arm:arm.finish(gl),leg:leg.finish(gl)};}
const _WM=M4.id(),_WM2=M4.id(),_WM3=M4.id();
function drawWalker(wk,x,y,z,yaw,phase,amp,crouch){
 M4.trs(_WM,x,y-(crouch||0),z,yaw,0,0);R.draw(wk.torso,_WM);
 const sw=Math.sin(phase)*amp;
 const parts=[[wk.arm,.28,1.4,sw],[wk.arm,-.28,1.4,-sw],[wk.leg,.11,.82,-sw],[wk.leg,-.11,.82,sw]];
 for(const[m,px,py,a]of parts){M4.trans(_WM2,px,py,0);M4.rotX(_WM3,a);M4.mul(_WM3,_WM2,_WM3);M4.mul(_WM3,_WM,_WM3);R.draw(m,_WM3);}}

/* ================= رسم سيارة كاملة ================= */
const _CM=M4.id(),_PM=M4.id(),_PM2=M4.id(),_PM3=M4.id();
// s: {x,y,z,yaw,pitch,roll,steer,spin,hood,door,trunk,battery,flat:[4]} (hood.. 0..1)
function drawCar(model,s){
 M4.trs(_CM,s.x,s.y,s.z,s.yaw,s.pitch||0,s.roll||0,model.scale||1);R.draw(model.body,_CM);
 if(model.bedMesh)R.draw(model.bedMesh,_CM);
 if(model.camper){R.draw(model.camper,_CM);const dm=s.cdoor?model.camperOpen:model.camperShut;if(dm)R.draw(dm,_CM);}if(model.detail)R.draw(model.detail,_CM);
 if(s.int&&model.interior){R.draw(model.interior,_CM);if(model.interior2)R.draw(model.interior2,_CM);
  const sw=model.sw;M4.trans(_PM,sw.pos[0],sw.pos[1],sw.pos[2]);M4.rotX(_PM2,sw.tilt);M4.mul(_PM3,_PM,_PM2);M4.rotZ(_PM2,-(s.steer||0)*5.5);M4.mul(_PM3,_PM3,_PM2);M4.mul(_PM3,_CM,_PM3);R.draw(sw.mesh,_PM3);}
 if(model.bay&&(s.hood||0)>0.02)R.draw(model.bay,_CM);
 if(model.battery&&s.battery&&(s.hood||0)>0.02){M4.trans(_PM,model.batPos[0],model.batPos[1],model.batPos[2]);M4.mul(_PM,_CM,_PM);R.draw(model.battery,_PM);}
 for(const k of['hood','door','trunk']){const p=model.parts[k];if(!p)continue;const o=(s[k]||0)*p.open;
  M4.trans(_PM,p.hinge[0],p.hinge[1],p.hinge[2]);if(p.axis==='x')M4.rotX(_PM2,o);else M4.rotY(_PM2,o);M4.mul(_PM3,_PM,_PM2);M4.mul(_PM3,_CM,_PM3);R.draw(p.mesh,_PM3);}
 if(model.arches)for(const a of model.arches){M4.trans(_PM,a.x,a.y,a.z);M4.mul(_PM,_CM,_PM);R.draw(model.archMesh,_PM);}
 for(let i=0;i<model.wheels.length;i++){const w=model.wheels[i];const flat=s.flat&&s.flat[i%4]?0.8:1;
  M4.trans(_PM,w.x,w.y+((s.susp&&s.susp[i])||0)-(1-flat)*w.r,w.z);
  M4.rotY(_PM2,(w.steer?(s.steer||0):0)+(w.side<0?PI:0));M4.mul(_PM3,_PM,_PM2);
  M4.rotX(_PM2,((w.z>0||s.spinR===undefined)?(s.spin||0):s.spinR)*(w.side<0?-1:1)); // العجلة المقلوبة PI تدور بعكس الاتجاه
  M4.mul(_PM3,_PM3,_PM2);
  if(flat<1){const k=flat;_PM3[4]*=k;_PM3[5]*=k;_PM3[6]*=k;_PM3[8]*=k;_PM3[9]*=k;_PM3[10]*=k;}
  M4.mul(_PM3,_CM,_PM3);R.draw(w.mesh,_PM3);}
}

/* ================= المقصورة الداخلية (منظور السائق) ================= */
const LEATHER=[.07,0,.02];
const INT_PAL={
 sedan:{seat:'#b3895c',dark:'#1c1a19',trim:'#5a3a22',acc:'#c9a05a',roof:'#a89c84',carpet:'#2b2724',lux:1},
 sport:{seat:'#17171a',dark:'#0f0f11',trim:'#2a2b30',acc:'#e03a2a',roof:'#18181b',carpet:'#101012',stitch:'#c0262a',lux:1},
 caravan:{seat:'#cdbfa4',dark:'#24242a',trim:'#4b3a2a',acc:'#ffb860',roof:'#d8d0be',carpet:'#3a3630',lux:1},suv:{seat:'#cdbfa4',dark:'#24242a',trim:'#4b3a2a',acc:'#ffb860',roof:'#d8d0be',carpet:'#3a3630',lux:1},
 hatch:{seat:'#5d636c',dark:'#1d1f22',trim:'#33363b',acc:'#9fb4c4',roof:'#8b9096',carpet:'#26282b',lux:0},
 classic:{seat:'#e0d3b4',dark:'#2a2420',trim:'#7a5230',acc:'#ffd890',roof:'#cbbf9f',carpet:'#4a2f26',lux:1,chrome:1},
 van:{seat:'#80858c',dark:'#222428',trim:'#3a3d42',acc:'#7fd0ff',roof:'#b8bcc2',carpet:'#2a2c2f',lux:0},
 super:{seat:'#141416',dark:'#0c0c0e',trim:'#1d1e22',acc:'#ff5a00',roof:'#151517',carpet:'#0c0c0e',stitch:'#ff5a00',lux:1},
 pickup:{seat:'#8b6a48',dark:'#1e1c1a',trim:'#3a2e24',acc:'#ffb860',roof:'#b9b09c',carpet:'#2d2824',lux:0},
 truck:{seat:'#4a4f57',dark:'#1d1f22',trim:'#33363b',acc:'#ffb860',roof:'#9aa0a6',carpet:'#26282b',lux:0},
 tanker:{seat:'#4a4f57',dark:'#1d1f22',trim:'#33363b',acc:'#ffb860',roof:'#9aa0a6',carpet:'#26282b',lux:0},
 bus:{seat:'#2a4a7a',dark:'#1d1f22',trim:'#33363b',acc:'#ffb860',roof:'#d0d4d8',carpet:'#2a2c2f',lux:0}};
const _IT1=M4.id(),_IT2=M4.id(),_IT3=M4.id();
function withRotX(mb,px,py,pz,a){M4.trans(_IT1,px,py,pz);M4.rotX(_IT2,a);M4.mul(_IT3,_IT1,_IT2);M4.trans(_IT1,-px,-py,-pz);M4.mul(_IT3,_IT3,_IT1);mb.setT(_IT3.slice());}
function seatMesh(mb,pal,x,zc,seatTop,wide,rake){
 const S=pal.seat,D=pal.dark;
 mb.box(x,seatTop-.08,zc,wide,.16,.52,S,LEATHER);mb.box(x,seatTop-.2,zc,wide*.9,.12,.4,D,MAT.flat);
 for(const s of[-1,1])mb.box(x+s*(wide/2-.04),seatTop-.03,zc,.09,.13,.5,D,LEATHER);
 withRotX(mb,x,seatTop-.05,zc-.22,rake||-.2);
 mb.box(x,seatTop+.3,zc-.26,wide,.62,.13,S,LEATHER);
 for(const s of[-1,1])mb.box(x+s*(wide/2-.04),seatTop+.3,zc-.22,.09,.58,.1,D,LEATHER);
 if(pal.lux)for(let i=-1;i<=1;i+=1)mb.box(x+i*wide*.22,seatTop+.3,zc-.197,.012,.55,.012,pal.stitch||'#3a2a1c',MAT.flat);
 mb.box(x,seatTop+.69,zc-.29,wide*.5,.17,.1,S,LEATHER);mb.clearT();
 for(const s of[-1,1])mb.box(x+s*wide*.14,seatTop+.74,zc-.27,.015,.12,.015,'#3a3a3e',MAT.flat);}
function roomWalls(mb,x0,x1,y0,y1,z0,z1,c,skipFront){const q=(a,b,cc,d,ref)=>mb.quad(a,b,cc,d,c,MAT.flat,ref);
 q([x0,y0,z0],[x0,y0,z1],[x0,y1,z1],[x0,y1,z0],[x0-9,(y0+y1)/2,0]);q([x1,y0,z0],[x1,y0,z1],[x1,y1,z1],[x1,y1,z0],[x1+9,(y0+y1)/2,0]);
 q([x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0],[0,(y0+y1)/2,z0-9]);if(!skipFront)q([x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1],[0,(y0+y1)/2,z1+9]);}

function makeInterior(M,I,pal){
 const gl=R.gl,mb=new MB();const fl=I.floorY,hw=I.hw,xd=I.xd;const lux=pal.lux;
 const seatTop=fl+(I.seatH||.22);
 // أرضية وجدران
 mb.quad([-hw,fl,I.zb],[hw,fl,I.zb],[hw,fl,I.zf],[-hw,fl,I.zf],pal.carpet,MAT.flat,[0,fl-5,0]);
 mb.quad([-hw*1.02,I.roofY-.04,I.hZ0-.12],[hw*1.02,I.roofY-.04,I.hZ0-.12],[hw*1.02,I.roofY-.04,I.hZ1+.12],[-hw*1.02,I.roofY-.04,I.hZ1+.12],pal.roof,MAT.flat,[0,I.roofY+5,0]);
 if(I.walls)roomWalls(mb,-hw,hw,fl,I.roofY-.04,I.zb,I.zf,pal.roof,true);
 for(const s of[-1,1]){const x=s*hw,yb=I.beltY-.04;
  mb.quad([x,fl,I.zb],[x,fl,I.zf-.35],[x,fl+(yb-fl)*.55,I.zf-.35],[x,fl+(yb-fl)*.55,I.zb],pal.dark,MAT.flat,[s*9,fl,0]);
  mb.quad([x,fl+(yb-fl)*.55,I.zb],[x,fl+(yb-fl)*.55,I.zf-.35],[x,yb,I.zf-.35],[x,yb,I.zb],pal.seat,LEATHER,[s*9,fl,0]);
  mb.box(x-s*.05,fl+(yb-fl)*.78,(I.zb+I.zf)/2-.1,.1,.07,(I.zf-I.zb)*.55,pal.trim,LEATHER);
  mb.box(x-s*.04,yb-.012,(I.zb+I.zf)/2-.1,.03,.012,(I.zf-I.zb)*.86,lux?pal.acc:pal.trim,lux?MAT.emit:MAT.flat);
  mb.cyl('x',x-s*.03,fl+(yb-fl)*.4,I.zf-.62,.09,.03,10,'#101012',MAT.flat,'#2a2a2e');
  mb.box(x-s*.04,yb-.08,I.zf-.62,.05,.04,.1,'#9aa0a6',MAT.chrome);
  // أعمدة داخلية
  if(I.pillars){const P=I.pillars;const xs=(y)=>x*0+s*(lerp(P.wb,P.wRoof,clamp((y-P.belt)/(P.roofY-P.belt),0,1))-.015);
   mb.quad([xs(P.belt),P.belt,P.zf0+.02],[xs(P.roofY),P.roofY,P.zr1],[xs(P.roofY),P.roofY,P.zr1-.1],[xs(P.belt),P.belt,P.zf0-.14],pal.roof,MAT.flat,[s*9,P.belt,0]);
   }}
 // الجدار الخلفي
 mb.quad([-hw,fl,I.zb+.01],[hw,fl,I.zb+.01],[hw,I.beltY,I.zb+.01],[-hw,I.beltY,I.zb+.01],pal.dark,MAT.flat,[0,fl,I.zb-9]);
 mb.quad([-hw,I.beltY,I.zb+.01],[hw,I.beltY,I.zb+.01],[hw,I.beltY+.02,I.zb+.5],[-hw,I.beltY+.02,I.zb+.5],pal.dark,MAT.flat,[0,I.beltY-5,I.zb]);
 // لوحة القيادة
 const dz=I.dashZ,dy=I.dashY,dw=hw;
 mb.box(0,(fl+dy)/2,(dz+I.zf)/2,dw*2,dy-fl,I.zf-dz,pal.dark,LEATHER);
 mb.quad([-dw,dy+.006,dz],[dw,dy+.006,dz],[dw,dy-.05,I.zf],[-dw,dy-.05,I.zf],pal.dark,LEATHER,[0,1,0]);
 mb.box(0,dy+.01,(dz+I.zf)/2-.05,dw*2-.04,.03,I.zf-dz-.2,pal.seat,LEATHER);
 mb.box(xd,dy+.06,dz+.2,.62,.12,.3,pal.dark,LEATHER);
 mb.box(0,dy-.18,dz-.006,dw*2-.12,.05,.02,pal.trim,LEATHER);
 if(pal.chrome)mb.box(0,dy-.215,dz-.01,dw*2-.1,.012,.015,'#d8dadc',MAT.chrome);
 // عدادات
 for(const gx of[-.105,.105]){mb.cyl('z',xd+gx,dy-.075,dz-.02,.072,.03,14,'#09090b',MAT.glass,'#09090b');mb.cyl('z',xd+gx,dy-.075,dz-.038,.058,.01,14,lux?pal.acc:'#d8f4ff',MAT.emit,false);
  mb.box(xd+gx,dy-.075,dz-.045,.004,.05,.004,'#ff3b30',MAT.emit);}
 mb.box(xd,dy-.075,dz-.03,.08,.06,.02,'#0b1a2a',MAT.glass);mb.box(xd,dy-.075,dz-.042,.06,.035,.01,'#6fe0ff',MAT.emit);
 // الشاشة الوسطية
 const sxp=(xd>0?-1:1)*.0;mb.box(-xd*.45,dy-.075,dz-.02,.34,.2,.04,'#08090b',MAT.glass);mb.box(-xd*.45,dy-.075,dz-.045,.3,.16,.012,lux?'#4fa8ff':'#6a7a88',MAT.emit);
 for(let i=0;i<3;i++)mb.box(-xd*.45,dy-.12+i*.04,dz-.052,.22-i*.04,.012,.006,'#e8f6ff',MAT.emit);
 // فتحات التكييف
 for(const vx of[xd*.0+.62*Math.sign(xd||1)*(hw>.7?.9:.6)*-1,-xd*.62,xd*1.7*0+(Math.sign(xd)*-.0)]){}
 for(const vx of[-hw+.2,-.1,.1,hw-.2]){mb.cyl('z',vx,dy-.02,dz-.012,.05,.02,10,'#16161a',MAT.flat,'#16161a');mb.cyl('z',vx,dy-.02,dz-.026,.042,.008,10,lux?'#cfd3d8':'#33363b',MAT.chrome,false);}
 // ممر الفتحة الأمامية (حاجز بين اللوحة والزجاج)
 // الكونسول
 const cz0=I.zE-.5,cz1=dz+.12;
 mb.box(0,fl+.2,(cz0+cz1)/2,.24,.42,cz1-cz0,pal.dark,LEATHER);mb.box(0,fl+.42,(cz0+cz1)/2,.26,.03,cz1-cz0,pal.seat,LEATHER);
 mb.box(0,fl+.45,cz0+.4,.2,.01,.5,lux?'#0a0a0c':pal.trim,MAT.glass);
 mb.cyl('y',0,fl+.5,cz1-.55,.012,.14,6,'#b0b4ba',MAT.chrome);mb.sphere(0,fl+.58,cz1-.55,.035,.04,.035,3,6,'#16161a',LEATHER);
 for(const s of[-1,1])mb.cyl('y',s*.05,fl+.435,cz0+.15,.032,.012,8,'#07070a',MAT.flat,false);
 if(lux)mb.box(0,fl+.425,cz0+.15,.2,.005,.14,pal.acc,MAT.emit);
 // المقاعد
 seatMesh(mb,pal,xd,I.zE-.12,seatTop,.5);seatMesh(mb,pal,-xd,I.zE-.12,seatTop,.5);
 if(I.rear){const zc=I.zE-.98;seatMesh(mb,pal,0,zc,seatTop,Math.min(1.35,hw*1.55));}
 // مرآة الرؤية الخلفية
 mb.box(0,I.mirrorY,I.mirrorZ,.2,.05,.025,'#101214',LEATHER);mb.box(0,I.mirrorY,I.mirrorZ-.005,.18,.036,.01,'#7d8a96',MAT.chrome);mb.box(0,I.mirrorY+.04,I.mirrorZ+.04,.015,.04,.02,'#111',MAT.flat);
 // ضوء السقف + فتحة سقف
 mb.box(0,I.roofY-.045,(I.hZ0+I.hZ1)/2+.1,.18,.015,.1,'#fff4d8',MAT.emit);
 if(lux&&I.sunroof)mb.box(0,I.roofY-.045,(I.hZ0+I.hZ1)/2-.15,.6,.012,.5,'#0a0e14',MAT.glass);
 interiorStyle(mb,I,pal,M.type||'sedan',fl,hw,xd,seatTop);
 // تفاصيل إضافية: مرايا شمس، أحزمة أمان، مقابض الأبواب، خياطة الطبلون
 for(const s of[-1,1]){const x=s*hw*.72;
  mb.box(x,I.roofY-.09,I.hZ0+.1,.3,.02,.18,'#15161a',LEATHER); // مرآة الشمس مطوية
  const ax=s*Math.abs(xd);
  mb.box(s*hw*.95,I.beltY-.02,I.zE-.05,.02,.03,.16,'#8d9298',MAT.chrome); // مقبض الباب الداخلي
  mb.box(s*hw*.92,fl+.28,I.zE+.05,.03,.1,.3,pal.trim||pal.dark,LEATHER); // جيب الباب
 }
 mb.box(0,I.dashY+.14,I.dashZ-.06,hw*1.5,.006,.01,pal.acc,MAT.emit); // خط خياطة الطبلون
 M.interior=mb.finish(gl);
 // مقود
 const sw=new MB(),r=.19,N=16;
 for(let k=0;k<N;k++){const a=k/N*TAU;M4.rotZ(_IT1,a);sw.setT(_IT1.slice());sw.box(0,r,0,TAU*r/N*1.12,.036,.04,'#17171a',LEATHER);}
 sw.clearT();sw.box(0,0,0,.34,.032,.032,'#17171a',LEATHER);sw.box(0,-.09,0,.034,.18,.032,'#17171a',LEATHER);
 sw.cyl('z',0,0,0,.062,.055,10,'#101012',LEATHER,'#222');sw.cyl('z',0,0,-.03,.03,.008,8,lux?pal.acc:'#888',lux?MAT.emit:MAT.chrome,false);
 if(lux)for(const s of[-1,1])sw.box(s*.11,.0,-.004,.07,.012,.012,'#cfd3d8',MAT.chrome);
 M.sw={mesh:sw.finish(gl),pos:[xd,I.wheelY,I.dashZ-.22],tilt:.5};
 M.eye=[xd,I.yE,I.zE];}

function interiorStyle(mb,I,pal,type,fl,hw,xd,seatTop){const dz=I.dashZ,dy=I.dashY,wood='#7a4a22';
 if(type!=='truck'&&type!=='tanker'&&type!=='bus'){const sx=Math.sign(xd||1);
  mb.box(xd,dy+.075,dz-.05,.5,.05,.2,pal.dark,LEATHER);mb.box(xd,dy+.05,dz-.13,.5,.03,.04,pal.dark,LEATHER);
  mb.box(xd-.07*sx,fl+.14,dz+.2,.1,.02,.06,'#222',MAT.flat);mb.box(xd-.07*sx,fl+.16,dz+.26,.012,.1,.012,'#333',MAT.flat);mb.box(xd+.1*sx,fl+.15,dz+.2,.07,.02,.12,'#222',MAT.flat);mb.box(xd+.1*sx,fl+.17,dz+.27,.012,.12,.012,'#333',MAT.flat);
  mb.box(-xd,dy-.2,dz-.012,.42,.2,.012,pal.trim,LEATHER);mb.box(-xd,dy-.1,dz-.02,.1,.02,.01,'#9aa0a6',MAT.chrome);
  for(let r=0;r<3;r++)for(let c=0;c<4;c++)mb.box(-xd*.45-.1+c*.067,dy-.15-r*.036,dz-.03,.04,.02,.01,r?'#2a2a2a':'#d8d8d8',MAT.flat);
  for(const s of[-1,1]){const x=s*(hw-.04);mb.box(x,I.beltY-.18,(I.zb+I.zf)/2,.07,.06,(I.zf-I.zb)*.5,pal.trim,LEATHER);mb.cyl('x',x,fl+.28,I.zf-.9,.07,.04,10,'#17171a',MAT.flat,'#2a2a2e');mb.box(x,I.beltY-.1,I.zf-.75,.04,.05,.12,'#111',MAT.flat);}
  mb.box(.12*sx,fl+.44,I.zE+.1,.03,.025,.18,'#222',MAT.flat);
  for(const s of[-1,1]){const x=s*Math.abs(xd);mb.quad([x+.2*sx,seatTop+.65,I.zE-.3],[x+.2*sx+.04,seatTop+.65,I.zE-.3],[x-.14*sx+.04,seatTop+.08,I.zE-.2],[x-.14*sx,seatTop+.08,I.zE-.2],'#151515',MAT.flat,[x,seatTop+.3,I.zE+1]);}}
 if(type==='sedan'){mb.box(0,dy-.01,(dz+I.zf)/2-.12,hw*2-.2,.012,.1,wood,LEATHER);mb.cyl('z',-xd*.2,dy-.05,dz-.012,.04,.012,12,'#e8e0c8',MAT.chrome,false);}
 else if(type==='sport'||type==='super'){for(const s of[-1,1]){mb.box(s*(Math.abs(xd)+.27),seatTop+.2,I.zE-.12,.1,.34,.5,pal.dark,LEATHER);mb.box(s*(Math.abs(xd)-.27),seatTop+.2,I.zE-.12,.1,.3,.5,pal.dark,LEATHER);mb.box(s*Math.abs(xd),seatTop+.56,I.zE-.38,.3,.12,.1,pal.dark,LEATHER);}
  mb.box(0,fl+.3,I.zE+.5,.3,.34,1.1,'#0e0e10',LEATHER);for(let i=0;i<6;i++)mb.box(0,fl+.49,I.zE+.1+i*.14,.2,.006,.03,pal.acc,MAT.emit);for(const s of[-1,1])mb.box(s*.1,dy+.02,dz-.03,.15,.012,.4,'#222',MAT.metal);}
 else if(type==='classic'){mb.box(0,dy-.07,dz-.012,hw*2-.15,.1,.012,wood,LEATHER);for(const gx of[-.105,.105])mb.cyl('z',xd+gx,dy-.075,dz-.045,.09,.012,16,'#d8dadc',MAT.chrome,false);for(let i=0;i<4;i++)mb.cyl('z',-xd*.4+(i-1.5)*.07,dy-.17,dz-.03,.016,.03,6,'#c9a95a',MAT.chrome);mb.box(0,seatTop+.04,I.zE-.12,hw*1.7,.1,.5,pal.seat,LEATHER);}
 else if(type==='pickup'||type==='truck'||type==='tanker'||type==='van'){mb.box(0,dy+.05,dz+.3,.4,.06,.2,'#2a2a2a',MAT.flat);mb.cyl('y',hw-.08,I.roofY-.55,I.zf-.3,.016,.5,6,'#222',MAT.metal);mb.sphere(.05,I.mirrorY-.1,I.mirrorZ,.025,.03,.025,3,6,'#2a9a40',MAT.flat);mb.box(-xd*.3,dy-.22,dz-.02,.18,.08,.05,'#111',MAT.flat);mb.cyl('z',-xd*.3-.05,dy-.22,dz-.05,.012,.02,6,'#c33',MAT.flat);for(let i=0;i<8;i++)mb.box((i%2?-1:1)*.22,fl+.012,I.zE-.3+(i>>1)*.2,.18,.008,.06,'#0a0a0a',MAT.flat);}
 else if(type==='hatch'){mb.box(0,dy-.015,(dz+I.zf)/2-.12,hw*2-.2,.015,.08,pal.acc,MAT.flat);for(const s of[-1,1])mb.cyl('z',s*.5,dy-.03,dz-.03,.045,.02,10,pal.acc,MAT.flat,false);}
 else if(type==='suv'){mb.box(0,I.roofY-.06,(I.hZ0+I.hZ1)/2,.2,.05,I.hZ1-I.hZ0-.3,pal.dark,LEATHER);for(let i=0;i<5;i++)mb.box(Math.abs(xd),seatTop+.18+i*.08,I.zE-.37,.4,.006,.01,pal.trim,LEATHER);mb.box(0,dy+.05,dz+.05,.5,.1,.2,pal.trim,LEATHER);}}
function buildInteriorPass(M,T,G){
 const c=T.cabin,belt=G.beltAt(c.zf0),pal=INT_PAL[M.type]||INT_PAL.sedan,hw0=G.widthAt(0)*.9-.015-.075;
 const floor=Math.max(T.gc+.1,T.gc+(T.type==='suv'||T.type==='pickup'||T.type==='van'?.26:.16)),seatH=T.type==='suv'||T.type==='pickup'||T.type==='van'?.3:.22;
 const seatTop=floor+seatH;const yE=Math.min(c.roofY-.2,seatTop+.62);
 const dashZ0=c.zf0-.42;const zE=dashZ0-.85;
 const xd=T.W*.19;
 const rear=(zE-.98)>(c.zb0+.34)&&(T.kind==='pass')&&T.type!=='sport'&&T.type!=='super';
 const dashZ=dashZ0;
 const I={xd,zE,yE,dashZ,dashY:belt-.05,hw:hw0,floorY:floor,seatH,roofY:c.roofY,beltY:belt,zb:c.zb0+.04,zf:c.zf0+.02,hZ0:c.zr0-.05,hZ1:c.zr1+.12,rear,
  mirrorY:c.roofY-.17,mirrorZ:c.zr1+.12,wheelY:belt-.08,sunroof:T.type==='sedan'||T.type==='suv'||T.type==='super'?false:false,
  pillars:{wb:G.wb(c.zf0),wRoof:c.wRoof,belt,roofY:c.roofY,zf0:c.zf0,zr1:c.zr1,bz:Math.min(c.zr1-.12,Math.max(c.zr0+.1,lerp(c.zr0,c.zr1,.5)*.6+T.doorZ[1]*.4))}};
 if(T.type==='sedan'||T.type==='suv')I.sunroof=true;
 makeInterior(M,I,pal);}
function buildInteriorTruck(M,T){const pal=INT_PAL.truck;
 const I={xd:.55,zE:2.85,yE:2.36,dashZ:3.38,dashY:1.95,hw:1.12,floorY:1.0,seatH:.4,roofY:2.68,beltY:1.9,zb:2.25,zf:3.86,hZ0:2.25,hZ1:3.8,rear:false,mirrorY:2.5,mirrorZ:3.6,wheelY:2.05,walls:true,sunroof:false};
 makeInterior(M,I,pal);M.sw.tilt=.15;}
function buildInteriorBus(M,T){const pal=INT_PAL.bus;
 const I={xd:.6,zE:4.3,yE:2.35,dashZ:4.95,dashY:2.0,hw:1.2,floorY:1.0,seatH:.4,roofY:3.2,beltY:2.0,zb:-5.4,zf:5.45,hZ0:-5.4,hZ1:5.4,rear:false,mirrorY:3.0,mirrorZ:5.0,wheelY:1.95,walls:true,sunroof:false};
 makeInterior(M,I,pal);
 const mb=new MB();for(let i=0;i<9;i++)for(const x of[-.7,.7])for(const s of[-.34,.34]){const z=3.2-i*.95;mb.box(x+s,1.4,z,.5,.14,.5,pal.seat,LEATHER);mb.box(x+s,1.75,z-.22,.5,.7,.1,pal.seat,LEATHER);}
 M.interior2=mb.finish(R.gl);M.sw.tilt=.1;}

/* ================= المرحلة 3أ: الطريق والتضاريس والبيئات والمواقع ================= */
const SEED=2026, TILE=100, CELL=5, NC=TILE/CELL, ROAD_HW=4.5, SHOULDER=2.2, BLK=600;
const GARAGE={cx:-46,cz:22,w:30,d:22,h:5.2};
/* ---- مناطق المواقع على الطريق (s = -z) ---- */
function rawKind(k){if(k<0)return'none';
 const r=hash2(k,77,SEED)/4294967296;let kind;
 if(k===0)kind='gas';else if(k===1)kind='dealer';else if(k%4===2)kind='gas';else if(k%5===4)kind='city';else if(r<.30)kind=VARK(k);else if(r<.55)kind='village';else if(r<.68)kind='dealer';else if(r<.70)kind='ruins';else if(r<.86)kind='abgas';else kind='none';
 if(k>1&&kind!=='gas'&&cruiseK(k*BLK+300)>.3)kind='none';
 if(kind==='detour')kind='none';
 return kind;}
function blockInfo(k){
 if(blockInfo.c[k])return blockInfo.c[k];
 const r2=hash2(k,91,SEED)/4294967296;let kind=rawKind(k);
 if(kind==='detour'&&(rawKind(k-1)==='detour'||k<4))kind='none';
 else if(kind!=='detour'&&kind!=='none'&&(rawKind(k-1)==='detour'||rawKind(k+1)==='detour'))kind='none';
 const hl={detour:600,gas:75,village:140,city:200,dealer:80,ruins:60,abgas:70,farm:45,abhouse:45,windfarm:35,oilfield:45,oasis:50,cabins:45,tunnel:135,none:0}[kind];
 const sc=k===0?400:k*BLK+300+(r2-.5)*120;
 return blockInfo.c[k]={k,kind,sc,hl,side:r2<.5?-1:1};
}
blockInfo.c={};
function flatK(s){ // 1 = قسم مستقيم ومسطح
 let m=0;const k0=Math.floor(s/BLK);
 for(let k=k0-1;k<=k0+1;k++){if(k<0)continue;const b=blockInfo(k);if(b.kind==='none')continue;m=Math.max(m,1-sstep(b.hl,b.hl+110,Math.abs(s-b.sc)));}
 return Math.max(m,1-sstep(60,260,s+30)); // منطقة البداية
}
/* ---- مسار الطريق ---- */
const RT=[0];const RT_STEP=4;
function heading(s){const ramp=sstep(80,900,s);const a=(Math.sin(s/430)+.75*Math.sin(s/181+1.7)+.4*Math.sin(s/770+.4))/2.15;const bm=biomeMix(s),m3=bm[3];return (.42*a*(1-.6*bm[1])+m3*.3*Math.sin(s/60+2))*ramp*(1-flatK(s)*.97)*(1-cruiseK(s));}
function roadX(z){const s=-z;if(s<=0)return 0;const i=s/RT_STEP;const n=Math.ceil(i)+1;
 while(RT.length<=n){const j=RT.length-1;RT.push(RT[j]-Math.tan(heading(j*RT_STEP))*RT_STEP);} // x تنقص أو تزيد حسب الاتجاه
 const f=Math.floor(i);return lerp(RT[f],RT[f+1],i-f);}
function roadY(z){const s=-z;if(s<=0)return 0;const ramp=sstep(40,700,s);return ramp*(.45*Math.sin(s/1500+.5)+.25*Math.sin(s/650+2));} // شبه مسطح: تموّج خفيف جداً
function roadHeading(z){return Math.atan2(roadX(z-2)-roadX(z+2),-4);} // اتجاه الطريق (زاوية yaw للأمام -z)
/* ---- البيئات ---- */
const BIOME_SEQ=[0,1,2,3,1,2,0,3,1];const ZONE=2600;
const DESERT_S0=4472,DESERT_LEN=50000;
function biomeMix(s){const w=[0,0,0,0];s=Math.max(0,s);if(s>DESERT_S0)s=s<=DESERT_S0+DESERT_LEN?DESERT_S0:s-DESERT_LEN;const u=s/ZONE,k=Math.floor(u),f=u-k;const a=BIOME_SEQ[k%BIOME_SEQ.length],b=BIOME_SEQ[(k+1)%BIOME_SEQ.length];const t=sstep(.72,1,f);w[a]+=1-t;w[b]+=t;return w;}
function biomeAt(s){const w=biomeMix(s);let b=0;for(let i=1;i<4;i++)if(w[i]>w[b])b=i;return b;}
const BIOME_NAME=['أراضي زراعية','صحراء','غابات','جبال'];
const GCOL=[[col('#6f7d45'),col('#8c8b4e')],[col('#dcc48c'),col('#c9a96a')],[col('#3f5e30'),col('#31502a')],[col('#7d776c'),col('#645f57')]];
const AMP=[7,15,13,55];
function hillAmp(s){const w=biomeMix(s);return w[0]*AMP[0]+w[1]*AMP[1]+w[2]*AMP[2]+w[3]*AMP[3];}
/* ---- ارتفاع التضاريس ---- */
function terrainH(x,z){
 const s=-z,xr=roadX(z),d=Math.abs(x-xr),yr=roadY(z);
 let mask=sstep(13,60,d)*(1-flatK(s)*.98);
 const gd=Math.hypot(x-GARAGE.cx,z-GARAGE.cz);mask*=sstep(55,150,gd);
 if(mask<=0)return yr;
 const n=(fbm(x*.0042,z*.0042,SEED)-.5)*2.2+ (fbm(x*.02,z*.02,SEED+5)-.5)*.35;
 let h=n*hillAmp(s);
 const w=biomeMix(s);if(w[3]>.05){const ridge=Math.abs(fbm(x*.003+9,z*.003,SEED+3)-.5)*2;h+=(1-ridge)*(1-ridge)*80*w[3]*sstep(30,170,d);}
 if(w[1]>.05){const dn=Math.pow(1-Math.abs(Math.sin((x*.9+z*.45)*.016+n*2.4)),1.6),dn2=1-Math.abs(Math.sin((z-x*.4)*.011+n));h=h*(1-w[1]*.55)+w[1]*(dn*19+dn2*7)*sstep(14,70,d);}
 return yr+h*mask+detourHill(x,z,xr,s);
}
function groundY(x,z){const d=Math.abs(x-roadX(z));if(d<roadHW(z)+SHOULDER+1)return roadY(z);return terrainH(x,z);}
function groundColor(x,z,y,s,d,out){
 const w=biomeMix(s);let r=0,g=0,b=0;const n=vnoise(x*.09,z*.09,SEED+11),n2=vnoise(x*.02,z*.02,SEED+4);
 for(let i=0;i<4;i++){if(w[i]<=0)continue;const c=mixc(GCOL[i][0],GCOL[i][1],n2*.7+n*.3);r+=c[0]*w[i];g+=c[1]*w[i];b+=c[2]*w[i];}
 const rel=y-roadY(z);
 if(w[3]>.2){const rock=col('#6d675d'),snow=col('#e9eef2');let c=[r,g,b];c=mixc(c,rock,sstep(8,40,rel)*w[3]);c=mixc(c,snow,sstep(42,70,rel+n*10)*w[3]);r=c[0];g=c[1];b=c[2];}
 const gr=1-sstep(8.5,13.5,d);if(gr>0){const gc=col('#8a8579');r=lerp(r,gc[0],gr*.85);g=lerp(g,gc[1],gr*.85);b=lerp(b,gc[2],gr*.85);}
 const k=.88+n*.24;out[0]=r*k;out[1]=g*k;out[2]=b*k;return out;}
/* ---- حقيبة المسافة: أقرب موقع من نوع معين بعد s ---- */
function nextPOI(s,kind,dir){dir=dir||1;let k=Math.max(0,Math.floor(s/BLK));for(let i=0;i<30;i++,k+=dir){if(k<0)return null;const b=blockInfo(k);if(b.kind===kind&&(dir>0?b.sc>s+30:b.sc<s-30))return b;}return null;}
/* ---- جبال بعيدة (حلقة حول الكاميرا) ---- */
function buildFarRing(){const mb=new MB(),N=96,Rr=760;const base=col('#8d9db0');
 const H=a=>{const v=fbm(Math.cos(a)*2.3+9,Math.sin(a)*2.3,SEED);return 18+Math.pow(Math.abs(v-.4)*2.2,1.6)*260;};
 for(let i=0;i<N;i++){const a0=i/N*TAU,a1=(i+1)/N*TAU;const h0=H(a0),h1=H(a1);const p=(a,h)=>[Math.cos(a)*Rr,h,Math.sin(a)*Rr];
  const c=mixc(base,col('#dfe8f0'),clamp((h0-170)/90,0,1)*.7);mb.quad([Math.cos(a0)*Rr,-40,Math.sin(a0)*Rr],[Math.cos(a1)*Rr,-40,Math.sin(a1)*Rr],p(a1,h1),p(a0,h0),c,MAT.flat,[0,0,0]);}
 return mb.finish(R.gl);}

/* ================= المرحلة 3ب: المناطق (Tiles) والمباني والبث التدريجي ================= */
const MWIN=[.4,.9,0],MGL=[.8,0,.1],MROAD=[.07,0,1],MLINE=[.12,0,.9];
const WLD={tiles:new Map(),gen:null,genKey:null,farRing:null,building:0,visible:[]};
const tkey=(ix,iz)=>ix+','+iz;
function pick(rng,a){return a[Math.floor(rng()*a.length)];}
const SHIRTS=['#b5483a','#3a6fb0','#4f8a4c','#caa13a','#7a4fa3','#d0d0d0','#2f3a4a','#c97a2b'];
const PANTS=['#2d3748','#3b3226','#1f2933','#4a4f57'];const SKINS=['#e0b48c','#c68a5e','#8d5a3a','#f1c9a5','#a8714a'];

/* ---- مساعدات مجسمات مع تصادم ---- */
function cbox(T,mb,x0,x1,z0,z1,y0,y1,c,m,solid){mb.box((x0+x1)/2,(y0+y1)/2,(z0+z1)/2,x1-x0,y1-y0,z1-z0,c,m||MAT.wall);if(solid!==false)T.cols.push({t:'b',x0,x1,z0,z1,y0,y1});}
function windows(mb,face,c0,c1,y0,y1,rows,cols,lit,rng,fixedLit){ // face:'x+','x-','z+','z-' ; c0,c1 مدى المحور الآخر؛ مستوى الوجه=fp
 }
function winGrid(mb,axis,sg,fp,a0,a1,y0,y1,nx,ny,rng,litP){const dw=(a1-a0)/nx,dh=(y1-y0)/ny;
 for(let i=0;i<nx;i++)for(let j=0;j<ny;j++){const lit=rng()<litP;const u0=a0+i*dw+dw*.18,u1=a0+(i+1)*dw-dw*.18,v0=y0+j*dh+dh*.2,v1=y0+(j+1)*dh-dh*.2;
  const c=lit?'#ffd890':'#6c8797',m=lit?MWIN:MGL;
  if(axis==='x')mb.quad([fp+sg*.07,v0,u0],[fp+sg*.07,v0,u1],[fp+sg*.07,v1,u1],[fp+sg*.07,v1,u0],c,m,[fp-sg,(v0+v1)/2,(u0+u1)/2]);
  else mb.quad([u0,v0,fp+sg*.07],[u1,v0,fp+sg*.07],[u1,v1,fp+sg*.07],[u0,v1,fp+sg*.07],c,m,[(u0+u1)/2,(v0+v1)/2,fp-sg]);}}
function addNpc(T,o){T.npcs.push(Object.assign({shirt:'#3a6fb0',pants:'#2d3748',skin:'#e0b48c',hair:'#2a2018',yaw:0,vx:0,vz:0,phase:0},o));}

function buildShop(T,mb,x,z,w,d,h,fs,color,tint,rng,vk){
 const x0=x-w/2,x1=x+w/2,z0=z-d/2,z1=z+d/2,y0=roadY(z),dirIn=-fs,th=.3;
 mb.box(x,y0-.4,z,w+.6,1.0,d+.6,'#8c8a84',MAT.wall);
 mb.box(x,y0+.04,z,w,.08,d,'#bdb8ae',MAT.wall);T.floors.push({x0,x1,z0,z1,y:y0+.08});
 const xf=fs>0?x1:x0,xb=fs>0?x0:x1;const fw=fs>0?[x1-th,x1]:[x0,x0+th],bw=fs>0?[x0,x0+th]:[x1-th,x1];
 const gz=1.25;
 cbox(T,mb,bw[0],bw[1],z0,z1,y0,y0+h,color,MAT.wall);
 cbox(T,mb,x0,x1,z0,z0+th,y0,y0+h,color,MAT.wall);cbox(T,mb,x0,x1,z1-th,z1,y0,y0+h,color,MAT.wall);
 for(const[za,zb]of[[z0,z-gz],[z+gz,z1]]){T.cols.push({t:'b',x0:fw[0],x1:fw[1],z0:za,z1:zb,y0,y1:y0+h});T.hasPane=true;
  mb.box((fw[0]+fw[1])/2,y0+.45,(za+zb)/2,fw[1]-fw[0],.9,zb-za,color,MAT.wall);mb.box((fw[0]+fw[1])/2,y0+(2.4+h)/2,(za+zb)/2,fw[1]-fw[0],h-2.4,zb-za,color,MAT.wall);
  for(const zp of[za+.4,zb-.4])mb.box((fw[0]+fw[1])/2,y0+1.65,zp,fw[1]-fw[0],1.5,.8,color,MAT.wall);}
 cbox(T,mb,fw[0],fw[1],z-gz,z+gz,y0+2.55,y0+h,color,MAT.wall);
 for(const zz of[(z0+z-gz)/2,(z1+z+gz)/2]){const wd=(z-gz-z0)-1.6;mb.quad([xf+fs*.03,y0+.9,zz-wd/2],[xf+fs*.03,y0+.9,zz+wd/2],[xf+fs*.03,y0+2.4,zz+wd/2],[xf+fs*.03,y0+2.4,zz-wd/2],'#9cc4d8',MAT.pane,[xf-fs,y0+1.5,zz]);}
 mb.box(x,y0+h+.17,z,w+.6,.34,d+.6,'#4a4a50',MAT.wall);T.cols.push({t:'b',x0:x0-.3,x1:x1+.3,z0:z0-.3,z1:z1+.3,y0:y0+h,y1:y0+h+.35});
 mb.box(xf+fs*.2,y0+h-.5,z,.4,.9,6,tint,[.2,.7,0]);
 // الداخل
 const xc=xf+dirIn*4.3;cbox(T,mb,Math.min(xc,xc+dirIn*.9),Math.max(xc,xc+dirIn*.9),z-3,z+3,y0+.08,y0+1.1,'#6b4a2f',MAT.wall);
 mb.box(xc+dirIn*.45,y0+1.12,z,1,.05,6.1,'#d8d0c0',MAT.wall);
 for(let i=0;i<3;i++){const sz=z0+2.2+i*(d-4.4)/2;const sx=xb+dirIn*(th+.35);
  cbox(T,mb,Math.min(sx-.35,sx+.35),Math.max(sx-.35,sx+.35),sz-.9,sz+.9,y0+.08,y0+2.2,'#59606a',MAT.wall);
  for(let lv=0;lv<4;lv++)for(let q=0;q<3;q++)mb.box(sx-dirIn*.12,y0+.45+lv*.5,sz-.55+q*.55,.3,.3,.4,pick(rng,['#d33','#3a9','#eb3','#48d','#e7e','#fff']),MAT.flat);}
 for(let i=0;i<2;i++)for(let j=0;j<2;j++)mb.box(x-w*.2+i*w*.4,y0+h-.1,z-d*.2+j*d*.4,2.4,.08,.5,'#fff7dd',MAT.emit);
 const vx=xc+dirIn*1.4;
 addNpc(T,{kind:'vendor',vk,x:vx,z:z,y:y0+.08,yaw:fs>0?PI/2:-PI/2,shirt:pick(rng,SHIRTS),pants:pick(rng,PANTS),skin:pick(rng,SKINS),hair:'#1b1410'});
 T.inter.push({kind:'vendor',vk,x:vx,z,y:y0+.08,r:3.2});
 return{x0,x1,z0,z1};}

function buildHouse(T,mb,x,z,w,d,h,fs,rng){const y0=roadY(z);const c=pick(rng,['#e0d5bf','#d9c7a3','#c9d3d6','#e3c8b0','#cfd8c2']);const rc=pick(rng,['#8a3a2c','#5a5f66','#7b4a2a']);
 mb.box(x,y0-.3,z,w+.4,.8,d+.4,'#8c8a84',MAT.wall);
 cbox(T,mb,x-w/2,x+w/2,z-d/2,z+d/2,y0,y0+h,c,MAT.wall);
 mb.gable(x,y0+h,z,w+.8,2.2,d+.8,rc,MAT.wall,c);
 const xf=x+fs*(w/2);winGrid(mb,'x',fs,xf,z-d/2+1,z+d/2-1,y0+1,y0+h-.4,2,1,rng,.5);
 mb.box(xf+fs*.03,y0+1.1,z,.06,2.2,1.1,'#5a3a22',MAT.flat);
 winGrid(mb,'z',1,z+d/2,x-w/2+1.2,x+w/2-1.2,y0+1,y0+h-.4,2,1,rng,.4);}
function buildBldg(T,mb,x,z,w,d,h,fs,rng){const y0=roadY(z);const c=pick(rng,['#a9a69f','#c4b8a2','#8f979e','#b7a58f','#9aa5ad']);
 mb.box(x,y0-.3,z,w+.4,.8,d+.4,'#777',MAT.wall);cbox(T,mb,x-w/2,x+w/2,z-d/2,z+d/2,y0,y0+h,c,MAT.wall);
 mb.box(x,y0+h+.15,z,w+.3,.3,d+.3,'#55585c',MAT.wall);
 const xf=x+fs*w/2,ny=Math.max(2,Math.floor(h/3.4));winGrid(mb,'x',fs,xf,z-d/2+1,z+d/2-1,y0+2.6,y0+h-.6,Math.floor(d/3.2),ny-1,rng,.55);
 winGrid(mb,'z',1,z+d/2,x-w/2+1,x+w/2-1,y0+2.6,y0+h-.6,Math.floor(w/3.2),ny-1,rng,.5);winGrid(mb,'z',-1,z-d/2,x-w/2+1,x+w/2-1,y0+2.6,y0+h-.6,Math.floor(w/3.2),ny-1,rng,.5);
 mb.box(xf+fs*.1,y0+1.6,z,.2,2.6,4,'#27323c',MGL);}
function buildLamp(T,mb,x,z,sg){const y0=roadY(z);mb.box(x,y0+3.6,z,.14,7.2,.14,'#3a3d42',MAT.metal);mb.box(x-sg*.7,y0+7.1,z,1.6,.12,.3,'#3a3d42',MAT.metal);mb.box(x-sg*1.3,y0+7.0,z,.7,.1,.3,'#fff2c0',MAT.emit);T.cols.push({t:'c',x,z,r:.2});}

function buildGas(T,mb,f,rng){const sg=f.sg,xr=roadX(f.z),z=f.z,y0=roadY(z);const cx=xr+sg*17;
 mb.quad([xr+sg*6.7,y0+.045,z-26],[xr+sg*48,y0+.045,z-26],[xr+sg*48,y0+.045,z+26],[xr+sg*6.7,y0+.045,z+26],'#3b3d41',MROAD,[0,-5,z]);
 for(let i=-5;i<=5;i+=2)mb.quad([xr+sg*40,y0+.055,z+i*4-.07],[xr+sg*47,y0+.055,z+i*4-.07],[xr+sg*47,y0+.055,z+i*4+.07],[xr+sg*40,y0+.055,z+i*4+.07],'#ddd',MLINE,[0,-5,z]);
 for(const dz of[-6.5,6.5])for(const dx of[-4.5,4.5])cbox(T,mb,cx+dx-.3,cx+dx+.3,z+dz-.3,z+dz+.3,y0,y0+5.4,'#d9d9d4',MAT.wall);
 mb.box(cx,y0+5.6,z,14,.5,17,'#d9d9d4',MAT.paint);mb.box(cx,y0+5.6,z,14.1,.14,17.1,'#c0392b',MAT.flat);T.cols.push({t:'b',x0:cx-7,x1:cx+7,z0:z-8.5,z1:z+8.5,y0:y0+5.3,y1:y0+5.9});
 for(const dz of[-4,4])for(const dx of[-3,3])mb.box(cx+dx,y0+5.3,z+dz,1.4,.06,.5,'#fff7dd',MAT.emit);
 for(const dz of[-4.5,4.5]){mb.box(cx,y0+.08,z+dz,1.6,.16,3.2,'#9a9a94',MAT.wall);const px=cx,pz=z+dz;
  mb.box(px,y0+.95,pz,.7,1.5,.45,'#e8e8e3',MAT.paint);mb.box(px,y0+1.55,pz,.72,.35,.47,'#c0392b',MAT.flat);mb.box(px-sg*.0,y0+1.2,pz+.24,.4,.28,.02,'#1b3a2b',[.3,.7,0]);
  T.cols.push({t:'b',x0:px-.45,x1:px+.45,z0:pz-.3,z1:pz+.3,y0,y1:y0+1.7});T.inter.push({kind:'pump',x:px,z:pz,y:y0,r:5});}
 mb.box(xr+sg*9,y0+4.8,z,.3,9.6,.3,'#444',MAT.metal);mb.box(xr+sg*9,y0+8.9,z,.5,2.2,3.2,'#1d6f42',[.2,.8,0]);
 buildShop(T,mb,xr+sg*34,z,14,11,3.8,-sg,pick(rng,['#e6dcc6','#d8e0e2']),'#d63a2a',rng,'shop');
 addNpc(T,{kind:'walker',x:cx+sg*3,z:z+11,y:y0,home:[cx,z+10],shirt:pick(rng,SHIRTS),pants:pick(rng,PANTS),skin:pick(rng,SKINS),hair:'#222'});}

function buildAbGas(T,mb,f,rng,tileId){const sg=f.sg,xr=roadX(f.z),z=f.z,y0=roadY(z),cx=xr+sg*17;
 mb.quad([xr+sg*6.7,y0+.045,z-26],[xr+sg*48,y0+.045,z-26],[xr+sg*48,y0+.045,z+26],[xr+sg*6.7,y0+.045,z+26],'#4a4944',MAT.ground,[0,-5,z]);
 for(let i=0;i<14;i++)mb.box(xr+sg*(10+rng()*36),y0+.05,z+(rng()-.5)*50,.5+rng()*1.6,.04,.4+rng()*1.2,'#2c2b28',MAT.ground); // شقوق وبقع
 const pil=[[-6.5,-4.5],[-6.5,4.5],[6.5,-4.5],[6.5,4.5]];pil.forEach((q,i)=>{const hh=i===3?2.4:5.4;cbox(T,mb,cx+q[1]-.3,cx+q[1]+.3,z+q[0]-.3,z+q[0]+.3,y0,y0+hh,'#8a8478',MAT.rust);});
 mb.quad([cx-7,y0+5.6,z-8.5],[cx+7,y0+5.6,z-8.5],[cx+7,y0+4.2,z+8.5],[cx-7,y0+4.2,z+8.5],'#7c7a70',MAT.rust,[cx,y0+10,z]);mb.quad([cx-7,y0+5.45,z-8.5],[cx-7,y0+4.05,z+8.5],[cx+7,y0+4.05,z+8.5],[cx+7,y0+5.45,z-8.5],'#5a574f',MAT.rust,[cx,y0,z]);
 for(const dz of[-4.5,4.5]){const px=cx,pz=z+dz;mb.box(px,y0+.08,pz,1.6,.16,3.2,'#77746b',MAT.wall);const tl=(rng()-.5)*.5;mb.box(px,y0+.85,pz,.7,1.4,.45,'#8c5a3a',MAT.rust);mb.box(px,y0+1.5,pz,.72,.3,.47,'#5a3a2a',MAT.rust);mb.box(px+.3,y0+.15,pz+.5*tl,.1,.1,1.4,'#222',MAT.flat);T.cols.push({t:'b',x0:px-.45,x1:px+.45,z0:pz-.3,z1:pz+.3,y0,y1:y0+1.7});}
 mb.box(xr+sg*9,y0+4.2,z,.3,8.4,.3,'#4a4540',MAT.rust);mb.box(xr+sg*9,y0+7.9,z+.6,.5,2.0,2.8,'#3d4a40',MAT.rust);mb.box(xr+sg*9+.3,y0+7.9,z+.6,.05,1.4,2.2,'#6a2a22',MAT.flat);
 const x0=xr+sg*28,x1=x0+10,zc0=z-6,zc1=z+6,h=3.6,fx=sg>0?x0:x1;
 cbox(T,mb,Math.min(x0,x1),Math.max(x0,x1),zc1-.3,zc1,y0,y0+h,'#a39a88',MAT.rust);cbox(T,mb,Math.min(x0,x1),Math.max(x0,x1),zc0,zc0+.3,y0,y0+h,'#a39a88',MAT.rust);
 cbox(T,mb,sg>0?x1-.3:x0,sg>0?x1:x0+.3,zc0,zc1,y0,y0+h,'#a39a88',MAT.rust);
 cbox(T,mb,sg>0?x0:x1-.3,sg>0?x0+.3:x1,zc0,z-2.2,y0,y0+h,'#a39a88',MAT.rust);cbox(T,mb,sg>0?x0:x1-.3,sg>0?x0+.3:x1,z+2.2,zc1,y0,y0+h,'#a39a88',MAT.rust);
 mb.box((x0+x1)/2,y0+h+.12,z,10.6,.24,12.6,'#4a4640',MAT.rust);mb.box((x0+x1)/2+(rng()-.5)*3,y0+h+.4,z+(rng()-.5)*4,3,.5,2.5,'#3a3733',MAT.rust);
 mb.box((x0+x1)/2,y0+.05,z,9.6,.1,11.4,'#6e6a5f',MAT.wall);T.floors.push({x0:Math.min(x0,x1),x1:Math.max(x0,x1),z0:zc0,z1:zc1,y:y0+.1});
 for(let i=0;i<5;i++)mb.box((x0+x1)/2+(rng()-.5)*7,y0+.5,z+(rng()-.5)*9,.8+rng(),.9,.8+rng(),pick(rng,['#5a4a3a','#6a3a2a','#4a5a4a']),MAT.rust);
 mb.box(xr+sg*14,y0+.6,z-12,.6,1.2,.6,'#a33',MAT.rust);mb.box(xr+sg*15,y0+.4,z-11,.6,.8,.6,'#a33',MAT.rust); // براميل
 T.inter.push({kind:'spawn-car',id:tileId+':a0',type:pick(rng,['sedan','suv','pickup','van','classic']),paint:'#777',variant:'wreck',x:xr+sg*32,z:z+15,yaw:rng()*TAU,price:0,cond:.12+rng()*.25,fuel:rng()*6});
 T.inter.push({kind:'spawn-car',id:tileId+':a1',type:pick(rng,['hatch','sedan','truck']),paint:'#777',variant:'wreck',x:xr+sg*20,z:z-18,yaw:rng()*TAU,price:0,cond:.1+rng()*.2,fuel:rng()*4});
 const loot=['jerrycan','battery','parts','tire','food','water','tools','money','jerrycan','eng_stock','eng_v6','eng_v6','eng_v8'];for(let i=0;i<5;i++)T.items.push({id:tileId+':l'+i,item:pick(rng,loot),n:1,x:(x0+x1)/2+rng()*8-4,z:z+rng()*10-5});
 if(rng()<.5)T.items.push({id:tileId+':lf',item:'jerrycan',n:1,x:cx+1.6,z:z+4.5});
 if(rng()<.08)T.items.push({id:tileId+':rare',item:pick(rng,['eng_stock','eng_v6','eng_v8','eng_v8','eng_turbo','eng_race','eng_v12','eng_v16']),n:1,x:(x0+x1)/2+2,z:z+3});}
function VARK_old(k){const b=biomeAt(Math.max(0,k*BLK+300)),r=hash2(k,13,SEED)/4294967296;
 if(b===0)return r<.45?'farm':r<.75?'windfarm':'none';if(b===1)return r<.35?'oilfield':r<.65?'oasis':r<.8?'windfarm':'none';if(b===2)return r<.65?'cabins':'none';return r<.75?'tunnel':'none';}
function VARK(k){const b=biomeAt(Math.max(0,k*BLK+300)),r=hash2(k,13,SEED)/4294967296;
 if(b===0)return r<.2?'farm':r<.4?'windfarm':r<.6?'abhouse':r<.82?'detour':'none';if(b===1)return r<.2?'oilfield':r<.36?'oasis':r<.48?'windfarm':r<.66?'abhouse':r<.9?'detour':'none';if(b===2)return r<.38?'cabins':r<.6?'abhouse':r<.82?'detour':'none';return r<.55?'tunnel':r<.7?'abhouse':'none';}
const DET_HALF=700,CLOSE_HALF=540,DET_OFF=280,HILL_H=55,HILL_LEN=430,HILL_W=210;
function detourOff(sc,side,s){return side*DET_OFF*Math.min(sstep(sc-DET_HALF,sc-DET_HALF+380,s),1-sstep(sc+DET_HALF-380,sc+DET_HALF,s));}
function closedAt(s){const k0=Math.floor(s/BLK);for(let k=k0-1;k<=k0+1;k++){if(k<0)continue;const b=blockInfo(k);if(b.kind==='detour'&&Math.abs(s-b.sc)<CLOSE_HALF)return true;}return false;}
function detourNear(x,z){const s=-z,k0=Math.floor(s/BLK);for(let k=k0-1;k<=k0+1;k++){if(k<0)continue;const b=blockInfo(k);if(b.kind!=='detour'||Math.abs(s-b.sc)>DET_HALF+20)continue;const xr=roadX(z);if(Math.abs(x-xr-detourOff(b.sc,b.side,s))<12)return true;if(Math.abs(s-b.sc)<CLOSE_HALF+8&&Math.abs(x-xr)<34)return true;}return false;}
function detourHill(x,z,xr,s){let h=0;const k0=Math.floor(s/BLK);for(let k=k0-1;k<=k0+1;k++){if(k<0)continue;const b=blockInfo(k);if(b.kind!=='detour')continue;const ds=(s-b.sc)/HILL_LEN;if(ds<=-1||ds>=1)continue;const dl=((x-xr)*b.side-DET_OFF)/HILL_W;if(dl<=-1||dl>=1)continue;const q=(1-ds*ds)*(1-dl*dl);h+=HILL_H*q*q;}return h;}
function arrowSign(mb,x,y,z,d){mb.box(x,y+3.6,z,5.2,3.2,.25,'#1a1a1a',MAT.flat);mb.box(x-2.1,y+1.6,z,.22,3.2,.22,'#555',MAT.metal);mb.box(x+2.1,y+1.6,z,.22,3.2,.22,'#555',MAT.metal);
 const zz=z+.16,yy=y+3.6,R=[x,yy,z+9];mb.quad([x-1.9*d,yy-.42,zz],[x+.3*d,yy-.42,zz],[x+.3*d,yy+.42,zz],[x-1.9*d,yy+.42,zz],'#ffcc00',MAT.emit,R);mb.tri([x+.3*d,yy-1.15,zz],[x+.3*d,yy+1.15,zz],[x+2.1*d,yy,zz],'#ffcc00',MAT.emit,R);}
function holeWall(T,mb,ax,fx,t,a0,a1,h0,h,holes,c,m){holes.sort((p,q)=>p.u0-q.u0);let cur=a0;
 const put=(u0,u1,y0,y1)=>{if(u1-u0<.02||y1-y0<.02)return;if(ax==='x')cbox(T,mb,u0,u1,fx,fx+t,h0+y0,h0+y1,c,m);else cbox(T,mb,fx,fx+t,u0,u1,h0+y0,h0+y1,c,m);};
 for(const q of holes){put(cur,q.u0,0,h);put(q.u0,q.u1,0,q.y0);put(q.u0,q.u1,q.y1,h);cur=q.u1;}put(cur,a1,0,h);}
const VARB={
 detourSeg(T,mb,f,fr,fid){const sc=f.sc,s0=f.s0,side=f.side;const P=s=>[roadX(-s)+detourOff(sc,side,s),-s];
  for(let s=s0-20;s<s0+20;s+=4){const oa=detourOff(sc,side,s),ob=detourOff(sc,side,s+4);if(Math.abs(oa)<7&&Math.abs(ob)<7)continue;const a=P(s),b=P(s+4),ya=groundAt(a[0],a[1])+.07,yb=groundAt(b[0],b[1])+.07,w=3.2;
   mb.quad([a[0]-w,ya,a[1]],[a[0]+w,ya,a[1]],[b[0]+w,yb,b[1]],[b[0]-w,yb,b[1]],'#8f7550',MAT.ground,[a[0],ya-5,a[1]]);
   for(const o of[-1.3,1.3])mb.quad([a[0]+o-.35,ya+.015,a[1]],[a[0]+o+.35,ya+.015,a[1]],[b[0]+o+.35,yb+.015,b[1]],[b[0]+o-.35,yb+.015,b[1]],'#6e573b',MAT.ground,[a[0],ya-5,a[1]]);}
  if(f.i===-17){const x=roadX(-s0)+side*(roadHW(-s0)+SHOULDER+3),y=roadY(-s0);arrowSign(mb,x,y,-s0,side);}},
 detourGate(T,mb,f,fr,fid){const side=f.side,sb=f.sb,z=-sb,xr=roadX(z),y=roadY(z),HW=roadHW(z)+SHOULDER+14;let n=0;
  for(let x=-HW;x<=HW;x+=2.6,n++){const wx=xr+x,gy=Math.abs(x)<roadHW(z)+SHOULDER+1?y:groundAt(wx,z);cbox(T,mb,wx-1.2,wx+1.2,z-.3,z+.3,gy,gy+.9,n%2?'#e8e8e4':'#d9402a',MAT.flat);}
  mb.box(xr,y+1.5,z,.2,.1,.2,'#ffb000',MAT.emit);arrowSign(mb,xr+side*4,y+.9,z+1.2*-f.sg2,side);},
 abhouse(T,mb,f,fr,fid){const sg=f.cx>roadX(f.cz)?1:-1;
  for(let i=0;i<2;i++){const x=f.cx+sg*i*5,z=f.cz+(i?18:-14),y=groundAt(x,z),w=8+fr()*2,d=7+fr()*2,h=3.1,c=pick(fr,['#b8a888','#a89d86','#bcae92']),t=.3;
   const xf=sg>0?x-w/2:x+w/2,xb=sg>0?x+w/2:x-w/2,xa=Math.min(x-w/2,x+w/2),xz=Math.max(x-w/2,x+w/2),z0=z-d/2,z1=z+d/2;
   const bx0=sg>0?xb-t:xb,bx1=sg>0?xb:xb+t,fx0=sg>0?xf:xf-t;
   mb.box(x,y+.03,z,w,.1,d,'#6d675d',MAT.wall);T.floors.push({x0:xa,x1:xz,z0,z1,y:y+.08});
   cbox(T,mb,bx0,bx1,z0,z1,y,y+h,c,MAT.wall);
   holeWall(T,mb,'x',z0,t,xa,xz,y,h,[{u0:x-1.1,u1:x+1.1,y0:1,y1:2.2}],c,MAT.wall);holeWall(T,mb,'x',z1-t,t,xa,xz,y,h,[{u0:x-.8,u1:x+1.4,y0:1.1,y1:2.3}],c,MAT.wall);
   holeWall(T,mb,'z',fx0,t,z0,z1,y,h,[{u0:z-.95,u1:z+.95,y0:0,y1:2.3},{u0:z+d/2-2.4,u1:z+d/2-.9,y0:1,y1:2.2},{u0:z-d/2+.9,u1:z-d/2+2.4,y0:1,y1:2.2}],c,MAT.wall);
   mb.box(x,y+h+.1,z+d*.22,w+.5,.22,d*.56,'#6a4a3a',MAT.rust);for(let k=0;k<5;k++)mb.box(x,y+h+.35,z-d*.45+k*d*.14,w+.4,.14,.16,'#4a3a2a',MAT.rust);
   mb.quad([xa,y+h+.1,z-d*.06],[xz,y+h+.1,z-d*.06],[xz,y+.35,z-d*.5],[xa,y+.35,z-d*.5],'#5c4636',MAT.rust,[x,y+h+3,z-d*.3]);
   for(let k=0;k<7;k++)mb.box(x+(fr()-.5)*w*.8,y+.15,z+(fr()-.5)*d*.8,.4+fr()*.9,.25+fr()*.4,.4+fr()*.9,pick(fr,['#5c4a3a','#8a8070','#3a352f']),MAT.rust);
   for(let k=0;k<3;k++)mb.box(fx0+(sg>0?-.02:.02),y+1+fr()*1.4,z+(fr()-.5)*d*.7,.04,.5+fr()*.5,.8+fr()*.8,pick(fr,['#2a6fb0','#b03a2a','#2a2a2a']),MAT.flat);
   for(let k=0;k<3;k++)T.items.push({id:fid+':h'+i+k,item:pick(fr,['food','water','tools','parts','jerrycan','money','battery','eng_stock','eng_v6']),n:1,x:x+(fr()-.5)*w*.6,z:z+(fr()-.5)*d*.6});}
  const tx=f.cx-sg*7,tz=f.cz+4,ty=groundAt(tx,tz);mb.cyl('y',tx,ty+2.2,tz,.25,4.4,6,'#4a3a2a',MAT.flat,true,.14);for(let k=0;k<5;k++){const a=k*1.3;mb.box(tx+Math.cos(a)*.9,ty+4+k*.25,tz+Math.sin(a)*.9,1.8,.1,.1,'#3a2f24',MAT.flat);}T.cols.push({t:'c',x:tx,z:tz,r:.4});
  T.inter.push({kind:'spawn-car',id:fid+':w0',type:pick(fr,['sedan','pickup','suv','classic']),paint:'#777',variant:'wreck',x:f.cx-sg*9,z:f.cz-6,yaw:fr()*TAU,price:0,cond:.1+fr()*.2,fuel:fr()*2});
  if(fr()<.1)T.items.push({id:fid+':rr',item:pick(fr,['eng_v6','eng_v8','eng_turbo','eng_v12','eng_race']),n:1,x:f.cx+sg*3,z:f.cz+2});},
 tunnelSeg(T,mb,f){const z=f.z,xr=roadX(z),y=roadY(z),HW=roadHW(z)+SHOULDER+.8,L=40,ro=y+6.4;
  for(const sg of[-1,1])cbox(T,mb,Math.min(xr+sg*HW,xr+sg*(HW+1.8)),Math.max(xr+sg*HW,xr+sg*(HW+1.8)),z-L/2,z+L/2,y-.3,ro+1,'#8a8478',MAT.rust);
  mb.box(xr,ro+.6,z,2*HW+3.6,1.2,L,'#55524b',MAT.wall);mb.box(xr,ro+4.6,z,2*HW+22,8,L,'#6e695f',MAT.ground,.55);
  mb.box(xr,ro-.08,z,.6,.12,.6,'#ffe9b0',MAT.emit);mb.box(xr,ro-.08,z+L/4,.6,.12,.6,'#ffe9b0',MAT.emit);
  if(f.i===-3||f.i===3){const zz=f.i<0?z+L/2:z-L/2;mb.box(xr,ro+1.4,zz,2*HW+5,2.6,.6,'#9a9486',MAT.wall);}},
 turbine(T,mb,f,fr){const x=f.cx,z=f.cz,y=groundAt(x,z),hh=62,hx=x,hy=y+hh,hz=z+1.2;
  mb.cyl('y',x,y+hh/2,z,1.1,hh,12,'#ecebe6',MAT.flat,true,.55);mb.box(hx,hy,z+.3,2.2,2.4,5,'#e4e3de',MAT.flat);mb.sphere(hx,hy,hz+1.8,1.2,1.2,1.2,5,8,'#d9d8d2',MAT.flat);
  const a0=fr()*TAU;for(let k=0;k<3;k++){const a=a0+k*TAU/3,d=[Math.cos(a),Math.sin(a)],n=[-d[1],d[0]];const Pp=(r,w)=>[hx+d[0]*r+n[0]*w,hy+d[1]*r+n[1]*w,hz+1.7];
   mb.tri(Pp(1,.9),Pp(1,-.5),Pp(38,0),'#f1f0ec',MAT.flat,[hx,hy,hz+9]);mb.tri(Pp(1,.9),Pp(1,-.5),Pp(38,0),'#f1f0ec',MAT.flat,[hx,hy,hz-9]);}
  T.cols.push({t:'c',x,z,r:1.4});},
 pump(T,mb,f,fr){const x=f.cx,z=f.cz,y=groundAt(x,z);mb.box(x,y+.2,z,3.4,.4,2.4,'#6a6a66',MAT.wall);mb.box(x-1.1,y+.9,z,.5,1,1.2,'#4a6a8a',MAT.rust);
  for(const s2 of[-.5,.5]){mb.box(x+.3,y+2.2,z+s2,.2,3.6,.2,'#3a3a38',MAT.rust);}mb.box(x+.3,y+3.9,z,.4,.4,2.2,'#d4a31f',MAT.rust);mb.box(x-1,y+3.6,z,2.6,.3,.5,'#d4a31f',MAT.rust);mb.box(x-2.2,y+3.1,z,.5,1.2,.5,'#b88a1a',MAT.rust);mb.box(x+1.7,y+3.5,z,.5,1.0,.6,'#444',MAT.rust);mb.cyl('y',x-2.2,y+1.2,z,.15,2.4,6,'#2a2a28',MAT.rust);
  T.cols.push({t:'b',x0:x-1.7,x1:x+1.7,z0:z-1.2,z1:z+1.2,y0:y,y1:y+1});},
 tanks(T,mb,f){const x=f.cx,z=f.cz;for(let i=0;i<3;i++){const tx=x+(i-1)*9,y=groundAt(tx,z);mb.cyl('y',tx,y+3,z,3.4,6,14,'#b9b9b2',MAT.rust,true);mb.sphere(tx,y+6,z,3.4,.9,3.4,3,10,'#a5a59e',MAT.rust);T.cols.push({t:'c',x:tx,z,r:3.5});}
  mb.box(x,groundAt(x,z+8)+.5,z+8,6,1,1.2,'#8a8a82',MAT.rust);},
 oasis(T,mb,f,fr){const x=f.cx,z=f.cz;let hm=-1e9;for(let k=0;k<12;k++)hm=Math.max(hm,groundAt(x+Math.cos(k*.52)*9,z+Math.sin(k*.52)*9));
  const ring=[];for(let k=0;k<14;k++){const a=k/14*TAU,r=8+Math.sin(k*2.3)*1.5;ring.push([x+Math.cos(a)*r,hm+.08,z+Math.sin(a)*r*.8]);}mb.poly(ring.reverse(),'#2f7f9a',MAT.glass,[x,hm-5,z]);
  for(let i=0;i<14;i++){const a=fr()*TAU,r=10+fr()*8,px=x+Math.cos(a)*r,pz=z+Math.sin(a)*r,py=groundAt(px,pz),h=6+fr()*3;mb.cyl('y',px,py+h/2,pz,.28,h,7,'#6b5238',MAT.flat,true,.16);
   for(let q=0;q<8;q++){const b=q/8*TAU+fr()*.4,C=[px,py+h,pz],tip=[px+Math.cos(b)*4,py+h-1.5,pz+Math.sin(b)*4],n=[-Math.sin(b),Math.cos(b)],m1=[px+Math.cos(b)*1.8+n[0]*.6,py+h+.3,pz+Math.sin(b)*1.8+n[1]*.6],m2=[px+Math.cos(b)*1.8-n[0]*.6,py+h+.3,pz+Math.sin(b)*1.8-n[1]*.6];
    mb.tri(C,m1,tip,'#3f6b2a',MAT.flat,[px,py+h-6,pz]);mb.tri(C,tip,m2,'#3f6b2a',MAT.flat,[px,py+h-6,pz]);mb.tri(C,m1,tip,'#4a7a30',MAT.flat,[px,py+h+6,pz]);mb.tri(C,tip,m2,'#4a7a30',MAT.flat,[px,py+h+6,pz]);}
   T.cols.push({t:'c',x:px,z:pz,r:.4});}
  const hx=x+f.sg*-18,hy=groundAt(hx,z);cbox(T,mb,hx-3,hx+3,z-2.5,z+2.5,hy,hy+2.8,'#c4a77a',MAT.wall);mb.box(hx,hy+2.9,z,6.6,.3,5.6,'#a98d62',MAT.wall);},
 cabins(T,mb,f,fr,fid){const x0=f.cx,z0=f.cz;for(let i=0;i<3;i++){const x=x0+(i-1)*14+fr()*3,z=z0+(fr()-.5)*30,y=groundAt(x,z),w=6+fr()*2,d=5+fr()*2;
   cbox(T,mb,x-w/2,x+w/2,z-d/2,z+d/2,y,y+2.8,pick(fr,['#7a5a3a','#6a4c30','#8a6a44']),MAT.wall);mb.gable(x,y+2.8,z,w+.8,1.8,d+.8,'#4a3a30',MAT.rust,'#7a5a3a');mb.box(x+w/4,y+4.4,z-d/4,.6,1.4,.6,'#6a625a',MAT.wall);
   mb.box(x,y+1.1,z+d/2+.02,.9,2.1,.06,'#3a2a1c',MAT.flat);mb.box(x+w/2-1.6,y+1.7,z+d/2+.02,1.1,.9,.06,'#9ec4d8',MAT.pane);
   for(let k=0;k<5;k++)mb.cyl('x',x-w/2-1,y+.2+k*.25,z+.5,.18,2,6,'#6a4a2a',MAT.flat,true);
   T.items.push({id:fid+':c'+i,item:pick(fr,['food','water','tools','jerrycan','parts','eng_stock']),n:1,x:x+2,z:z+d/2+1.5});}},
 farm(T,mb,f,fr,fid){const x=f.cx,z=f.cz,y=groundAt(x,z);cbox(T,mb,x-9,x+9,z-6,z+6,y,y+5,'#a33a2a',MAT.wall);mb.gable(x,y+5,z,18.6,4,12.6,'#6a4a40',MAT.rust,'#a33a2a');mb.box(x,y+2,z+6.05,5,4,.1,'#e8e0d0',MAT.flat);
  for(let i=0;i<2;i++){const sx=x+14+i*6,sy=groundAt(sx,z-4);mb.cyl('y',sx,sy+5,z-4,2.3,10,12,'#c9ccce',MAT.metal,true);mb.sphere(sx,sy+10,z-4,2.3,1.5,2.3,4,10,'#b4b8ba',MAT.metal);T.cols.push({t:'c',x:sx,z:z-4,r:2.4});}
  for(let i=0;i<6;i++){const bx=x-8+i*3.2,bz=z+11,by=groundAt(bx,bz);mb.cyl('z',bx,by+.7,bz,.8,1.4,10,'#c8b060',MAT.flat,true);}
  for(let i=0;i<16;i++){const fz=z-22+i*3,fx=x-16,fy=groundAt(fx,fz);mb.box(fx,fy+.6,fz,.12,1.2,.12,'#5a4a3a',MAT.flat);if(i<15){mb.box(fx,fy+.9,fz+1.5,.06,.08,3,'#6a5a48',MAT.flat);mb.box(fx,fy+.5,fz+1.5,.06,.08,3,'#6a5a48',MAT.flat);}}
  T.items.push({id:fid+':f',item:pick(fr,['jerrycan','food','tools','water']),n:1,x:x+3,z:z+8});}
};
function buildDealer(T,mb,f,rng,tileId){const sg=f.sg,xr=roadX(f.z),z=f.z,y0=roadY(z);const cx=xr+sg*28;
 mb.quad([xr+sg*6.7,y0+.045,z-30],[xr+sg*58,y0+.045,z-30],[xr+sg*58,y0+.045,z+30],[xr+sg*6.7,y0+.045,z+30],'#6a6b6e',MAT.road,[0,-5,z]);
 for(let i=-2;i<=2;i++){const pz=z-18+i*0+(i*0);}
 const names=['sedan','sport','suv','caravan','pickup','classic','van','hatch'];
 for(let i=0;i<4;i++){const tp=i===1?'caravan':(i===2?'giantcaravan':i===3?pick(rng,['bus','van']):pick(rng,names.filter(n=>n!=='caravan')));const zz=z-21+i*7.5;const st=CAR_TYPES[tp].st;
  T.inter.push({kind:'spawn-car',id:tileId+':d'+i,type:tp,paint:pick(rng,CAR_COLORS[tp]),x:cx-sg*4,z:zz,yaw:sg>0?-PI/2:PI/2,price:Math.round(st.price*(.8+rng()*.4)),cond:.8+rng()*.2,sale:true});}
 for(let i=-4;i<=4;i++)if(i!==0)mb.box(xr+sg*7.5,y0+.5,z+i*7,.1,1,.1,'#555',MAT.metal);
 // ورشة
 const wx=xr+sg*48,wz=z;cbox(T,mb,wx-8,wx+8,wz-9,wz-8.6,y0,y0+4.4,'#9aa0a6',MAT.wall);cbox(T,mb,wx-8,wx+8,wz+8.6,wz+9,y0,y0+4.4,'#9aa0a6',MAT.wall);cbox(T,mb,wx+(sg>0?7.6:-8),wx+(sg>0?8:-7.6),wz-9,wz+9,y0,y0+4.4,'#9aa0a6',MAT.wall);
 mb.box(wx,y0+4.55,wz,16.6,.3,18.6,'#4a4f56',MAT.wall);T.cols.push({t:'b',x0:wx-8.3,x1:wx+8.3,z0:wz-9.3,z1:wz+9.3,y0:y0+4.4,y1:y0+4.85});
 mb.box(wx-sg*.0,y0+.04,wz,16,.08,18,'#7a7870',MAT.wall);T.floors.push({x0:wx-8,x1:wx+8,z0:wz-9,z1:wz+9,y:y0+.08});
 for(let i=0;i<5;i++)mb.box(wx+(sg>0?6:-6),y0+.9,wz-6+i*3,1.2,1.8,1.2,pick(rng,['#2a5b9a','#a33','#383']),MAT.flat);
 mb.box(wx+(sg>0?-7.7:7.7),y0+1.6,wz,.3,2.2,12,'#c0392b',MAT.flat);
 addNpc(T,{kind:'vendor',vk:'dealer',x:cx+sg*(-9),z:z+22,y:y0,yaw:-sg*PI/2,shirt:'#2a3f6a',pants:'#222',skin:pick(rng,SKINS),hair:'#111'});T.inter.push({kind:'vendor',vk:'dealer',x:cx-sg*9,z:z+22,y:y0,r:3.6});
 addNpc(T,{kind:'vendor',vk:'parts',x:wx-sg*3,z:wz+2,y:y0+.08,yaw:sg>0?PI/2:-PI/2,shirt:'#d9822b',pants:'#2d3748',skin:pick(rng,SKINS),hair:'#222'});T.inter.push({kind:'vendor',vk:'parts',x:wx-sg*3,z:wz+2,y:y0+.08,r:3.4});}

function buildRuins(T,mb,f,rng,tileId){const sg=f.sg,xr=roadX(f.z),z=f.z,y0=roadY(z),cx=xr+sg*42;
 for(let i=0;i<7;i++){const a=i/7*TAU,wx=cx+Math.cos(a)*9,wz=z+Math.sin(a)*9;const hh=1.5+rng()*3.5,len=3+rng()*4;const ax=i%2;
  cbox(T,mb,wx-(ax?.25:len/2),wx+(ax?.25:len/2),wz-(ax?len/2:.25),wz+(ax?len/2:.25),y0,y0+hh,pick(rng,['#8e867a','#9c9285','#7b756b']),MAT.rust);}
 mb.box(cx,y0+.03,z,16,.06,16,'#6e6a62',MAT.wall);
 for(let i=0;i<2;i++)T.inter.push({kind:'spawn-car',id:tileId+':w'+i,type:pick(rng,['sedan','suv','pickup','hatch','van']),paint:'#777',variant:'wreck',x:cx+rng()*10-5,z:z+rng()*10-5,yaw:rng()*TAU,price:0,cond:.15+rng()*.25,fuel:rng()*8});
 if(rng()<.7)T.inter.push({kind:'spawn-car',id:tileId+':rare',type:pick(rng,['super','classic','sport']),paint:pick(rng,['#e8d200','#c2332b','#111']),x:cx,z:z,yaw:rng()*TAU,price:0,cond:.35+rng()*.3,fuel:3+rng()*6,noBattery:true,rare:true});
 const loot=['jerrycan','battery','parts','tire','food','water','tools','money'];for(let i=0;i<4;i++)T.items.push({id:tileId+':l'+i,item:pick(rng,loot),n:1,x:cx+rng()*14-7,z:z+rng()*14-7});}

function buildGarage(T,mb,rng){const G=GARAGE,x0=G.cx-G.w/2,x1=G.cx+G.w/2,z0=G.cz-G.d/2,z1=G.cz+G.d/2,y0=0,h=G.h,th=.4;
 mb.box(G.cx,-.5,G.cz,G.w+1,1.2,G.d+1,'#8c8a84',MAT.wall);mb.box(G.cx,.04,G.cz,G.w,.08,G.d,'#8d8f92',[.25,0,.5]);T.floors.push({x0,x1,z0,z1,y:.08});
 const c='#c9bfa8',gap=5;
 cbox(T,mb,x0,x0+th,z0,z1,y0,y0+h,c);cbox(T,mb,x0,x1,z0,z0+th,y0,y0+h,c);cbox(T,mb,x0,x1,z1-th,z1,y0,y0+h,c);
 cbox(T,mb,x1-th,x1,z0,G.cz-gap,y0,y0+h,c);cbox(T,mb,x1-th,x1,G.cz+gap,z1,y0,y0+h,c);cbox(T,mb,x1-th,x1,G.cz-gap,G.cz+gap,y0+4.0,y0+h,c);
 mb.box(G.cx,h+.2,G.cz,G.w+1,.4,G.d+1,'#5b5f66',MAT.wall);T.cols.push({t:'b',x0:x0-.5,x1:x1+.5,z0:z0-.5,z1:z1+.5,y0:h,y1:h+.4});
 mb.box(x1+.2,y0+h-.6,G.cz,.5,1,10,'#d6a21f',[.2,.7,0]);
 // نوافذ
 for(const zz of[z0,z1]){const sg=zz===z0?-1:1;for(let i=0;i<4;i++)mb.quad([x0+4+i*6.5,2.0,zz+sg*.43],[x0+7.5+i*6.5,2.0,zz+sg*.43],[x0+7.5+i*6.5,3.6,zz+sg*.43],[x0+4+i*6.5,3.6,zz+sg*.43],'#9cc4dc',[.6,.2,0],[x0+5,2.5,zz-sg*3]);}
 for(let i=0;i<3;i++)for(let j=0;j<2;j++)mb.box(x0+6+i*9,h-.15,G.cz-5+j*10,3,.1,.5,'#fff7e0',MAT.emit);
 // طاولة العمل وأدوات
 cbox(T,mb,x0+.4,x0+1.7,z0+3,z1-3,0.08,1.0,'#5a4a3a',MAT.wall);mb.box(x0+1.05,1.03,G.cz,1.4,.06,G.d-6,'#8a7358',MAT.wall);
 for(let i=0;i<4;i++){cbox(T,mb,x0+.6,x0+1.5,z0+1.2+i*2.2,z0+2.4+i*2.2,.08,.9,pick(rng,['#2a5b9a','#a33','#555']),MAT.flat);}
 cbox(T,mb,x1-3,x1-1.5,z1-4,z1-1.5,.08,1.1,'#2c5d35',MAT.flat);cbox(T,mb,x1-3,x1-1.5,z0+1.5,z0+3,.08,1.1,'#3b3b3b',MAT.flat);
 // لوحة أدوات على الجدار الخلفي
 mb.box(x0+.45,2.2,G.cz,.1,1.4,6,'#b08a4e',MAT.flat);for(let i=0;i<8;i++)mb.box(x0+.52,2.2,G.cz-2.7+i*.75,.06,1.0,.07,'#7a7f86',MAT.metal);
 // أغراض على الطاولة
 const bx=x0+1.05;
 T.items.push({id:'g:bat',item:'battery',n:1,x:bx,z:G.cz-2,y:1.1},{id:'g:tire',item:'tire',n:1,x:bx,z:G.cz+.5,y:1.1},{id:'g:can1',item:'jerrycan',n:1,x:bx,z:G.cz+2.4,y:1.1},{id:'g:can2',item:'jerrycan',n:1,x:x0+3,z:z1-2,y:.1},
  {id:'g:tools',item:'tools',n:1,x:bx,z:G.cz+4,y:1.1},{id:'g:food',item:'food',n:2,x:bx,z:G.cz-4,y:1.1},{id:'g:water',item:'water',n:2,x:bx,z:G.cz-5,y:1.1});
 // السيارات
 const cz=[19.5,24.5,14.5,29.5],cx=x0+8;
 T.inter.push({kind:'spawn-car',id:'g:A',type:'sedan',paint:'#aeb4bb',x:cx,z:cz[0],yaw:PI/2,price:0,cond:.65,fuel:3,noBattery:true,owned:true},
  {kind:'spawn-car',id:'g:B',type:'hatch',paint:'#e0a31a',x:cx,z:cz[1],yaw:PI/2,price:0,cond:.55,fuel:0,flat:[1,0,0,0],owned:true},
  {kind:'spawn-car',id:'g:C',type:'classic',paint:'#2f6e63',x:cx,z:cz[2],yaw:PI/2,price:0,cond:.4,fuel:6,engine:.3,owned:true},
  {kind:'spawn-car',id:'g:D',type:'pickup',paint:'#8a2b24',x:cx,z:cz[3],yaw:PI/2,price:0,cond:.5,fuel:2,noBattery:true,flat:[0,0,1,0],owned:true});
 // الرصيف الخارجي
 mb.quad([x1,.045,z0-2],[roadX(G.cz)-ROAD_HW-SHOULDER,.045,z0-2],[roadX(G.cz)-ROAD_HW-SHOULDER,.045,z1+2],[x1,.045,z1+2],'#76777a',MROAD,[0,-5,G.cz]);
 // لوحة MILE ZERO قرب الطريق
 mb.box(6,3.4,52,.3,6.8,.3,'#444',MAT.metal);mb.box(-6,3.4,52,.3,6.8,.3,'#444',MAT.metal);mb.box(0,6.0,52,13.6,2.0,.3,'#1d6f42',[.3,.5,0]);
 mb.box(0,6.95,52.0,13.6,.1,.34,'#f2f2f2',MAT.flat);mb.box(0,5.05,52.0,13.6,.1,.34,'#f2f2f2',MAT.flat);
 for(let i=0;i<3;i++)mb.box(-3.2+i*3.2,6.0,52.18,2.2,.9,.06,'#f2f2f2',MAT.flat);
 T.spawnPoint={x:G.cx+7,z:G.cz+7,yaw:-PI/2};}
/* ---- أنواع مزروعات ---- */
function pine(mb,x,y,z,sc,lod){mb.box(x,y+1*sc,z,.35*sc,2*sc,.35*sc,'#5a3d28',MAT.flat);
 if(lod){mb.cone(x,y+1.6*sc,z,1.6*sc,5*sc,5,'#2f5a30',MAT.flat,false);return;}
 for(let i=0;i<5;i++)mb.cone(x,y+(1.1+i*1.05)*sc,z,(2.2-i*.4)*sc,(2.4-i*.1)*sc,9,i%2?'#2a5230':'#3a6e3a',MAT.flat,false);}
function broad(mb,x,y,z,sc,lod,c){mb.box(x,y+1.3*sc,z,.45*sc,2.6*sc,.45*sc,'#5e4429',MAT.flat);
 if(lod){mb.sphere(x,y+3.6*sc,z,1.9*sc,1.6*sc,1.9*sc,3,5,c,MAT.flat);return;}mb.sphere(x,y+3.7*sc,z,2.1*sc,1.8*sc,2.1*sc,4,7,c,MAT.flat);mb.sphere(x+.9*sc,y+3.1*sc,z+.4*sc,1.3*sc,1.1*sc,1.3*sc,3,6,mixc(col(c),col('#fff'),.08),MAT.flat);}
function cactus(mb,x,y,z,sc){mb.cyl('y',x,y+1.4*sc,z,.28*sc,2.8*sc,6,'#4f7a45',MAT.flat);mb.cyl('y',x+.5*sc,y+1.5*sc,z,.16*sc,1.1*sc,5,'#4f7a45',MAT.flat);mb.cyl('x',x+.28*sc,y+1.2*sc,z,.14*sc,.6*sc,5,'#4f7a45',MAT.flat);}
function palm(mb,x,y,z,sc){mb.cyl('y',x,y+2.6*sc,z,.2*sc,5.2*sc,6,'#7a5c3a',MAT.flat);for(let i=0;i<6;i++){const a=i/6*TAU;mb.quad([x,y+5.2*sc,z],[x+Math.cos(a)*2.4*sc,y+4.6*sc,z+Math.sin(a)*2.4*sc],[x+Math.cos(a+.3)*2.2*sc,y+4.7*sc,z+Math.sin(a+.3)*2.2*sc],[x+Math.cos(a-.3)*.4*sc,y+5.3*sc,z+Math.sin(a-.3)*.4*sc],'#3f7a3a',MAT.flat,[x,y+3,z]);}}
function rockM(mb,x,y,z,sc,c){mb.sphere(x,y+.35*sc,z,1.1*sc,.75*sc,.9*sc,3,5,c,MAT.flat);}
function bush(mb,x,y,z,sc,c){mb.sphere(x,y+.4*sc,z,.8*sc,.55*sc,.8*sc,3,5,c,MAT.flat);}

/* ---- ميزات المواقع ---- */
function blockFeatures(k){
 if(blockFeatures.c[k])return blockFeatures.c[k];const b=blockInfo(k),rng=mulberry(hash2(k,55,SEED));const F=[];const sc=b.sc,sg=b.side;
 if(b.kind==='gas')F.push({t:'gas',z:-sc,sg,cx:roadX(-sc)+sg*24,cz:-sc});
 else if(b.kind==='dealer')F.push({t:'dealer',z:-sc,sg,cx:roadX(-sc)+sg*30,cz:-sc});
 else if(b.kind==='abgas')F.push({t:'abgas',z:-sc,sg,cx:roadX(-sc)+sg*24,cz:-sc});
 else if(b.kind==='detour'){for(let i=-17;i<=17;i++){const sx=sc+i*40;F.push({t:'detourSeg',sc,side:b.side,s0:sx,i,z:-sx,cx:roadX(-sx)+detourOff(sc,b.side,sx),cz:-sx});}for(const sg2 of[-1,1]){const sb=sc+sg2*(CLOSE_HALF-2);F.push({t:'detourGate',sc,side:b.side,sg2,sb,z:-sb,cx:roadX(-sb),cz:-sb});}}
 else if(b.kind==='abhouse')F.push({t:'abhouse',z:-sc,sg,cx:roadX(-sc)+sg*(roadHW(-sc)+SHOULDER+26),cz:-sc});
 else if(b.kind==='tunnel'){for(let i=-3;i<=3;i++)F.push({t:'tunnelSeg',i,z:-(sc+i*40),cx:roadX(-(sc+i*40)),cz:-(sc+i*40)});}
 else if(b.kind==='windfarm'){for(let i=-2;i<=2;i++){const z=-(sc+i*85),sg2=i%2?-sg:sg;F.push({t:'turbine',z,cx:roadX(z)+sg2*(42+rng()*20),cz:z});}}
 else if(b.kind==='oilfield'){for(let i=-3;i<=3;i++){const z=-(sc+i*45+rng()*10);F.push({t:'pump',z,cx:roadX(z)+sg*(30+rng()*25),cz:z});}F.push({t:'tanks',z:-sc,cx:roadX(-sc)+sg*62,cz:-sc});}
 else if(b.kind==='oasis')F.push({t:'oasis',z:-sc,sg,cx:roadX(-sc)+sg*42,cz:-sc});
 else if(b.kind==='cabins')F.push({t:'cabins',z:-sc,sg,cx:roadX(-sc)+sg*38,cz:-sc});
 else if(b.kind==='farm')F.push({t:'farm',z:-sc,sg,cx:roadX(-sc)+sg*52,cz:-sc});
 else if(b.kind==='ruins')F.push({t:'ruins',z:-sc,sg,cx:roadX(-sc)+sg*42,cz:-sc});
 else if(b.kind==='village'){for(let i=-4;i<=4;i++){const z=-(sc+i*30+rng()*10-5),s2=i%2?1:-1,x=roadX(z)+s2*(22+rng()*10);
   if(i===0)F.push({t:'shop',x:roadX(z)-sg*28,z,w:12,d:9,h:3.6,fs:sg,cx:roadX(z)-sg*28,cz:z});else F.push({t:'house',x,z,w:8+rng()*4,d:8+rng()*3,h:3+rng(),fs:-s2,cx:x,cz:z});}
  for(let i=0;i<3;i++){const z=-(sc-100+i*100);F.push({t:'walker',x:roadX(z)+(rng()<.5?10:-10),z,cx:roadX(z)+10,cz:z});}}
 else if(b.kind==='city'){for(let i=-6;i<=6;i++){const z=-(sc+i*30);for(const s2 of[-1,1]){const x=roadX(z)+s2*(25+rng()*3);
   if((i+(s2>0?1:0))%4===0&&Math.abs(i)<6)F.push({t:'shop',x:roadX(z)+s2*24,z,w:13,d:11,h:4.4,fs:-s2,cx:roadX(z)+s2*24,cz:z});else F.push({t:'bldg',x,z,w:20,d:24,h:11+rng()*34,fs:-s2,cx:x,cz:z});
   F.push({t:'lamp',x:roadX(z)+s2*8.5,z:z-15,sg:s2,cx:roadX(z)+s2*8.5,cz:z-15});}
   if(i%2===0)F.push({t:'walker',x:roadX(z)+8.5,z,cx:roadX(z)+8.5,cz:z});}}
 return blockFeatures.c[k]=F;}
blockFeatures.c={};
/* ================= توليد المنطقة (مولّد تدريجي) ================= */
function* tileGen(ix,iz,lod){
 const x0=ix*TILE,z0=iz*TILE,x1=x0+TILE,z1=z0+TILE;const id=tkey(ix,iz);const rng=mulberry(hash2(ix,iz,SEED+1));
 const T={key:id,ix,iz,lod,mesh:null,cols:[],floors:[],inter:[],npcs:[],items:[],x0,z0,x1,z1,ymin:-30,ymax:150};const mb=new MB();
 // --- الأرض ---
 const hs=new Float32Array((NC+1)*(NC+1));for(let j=0;j<=NC;j++)for(let i=0;i<=NC;i++)hs[j*(NC+1)+i]=terrainH(x0+i*CELL,z0+j*CELL);
 yield;const cc=[0,0,0],H=(i,j)=>hs[j*(NC+1)+i];let ymin=1e9,ymax=-1e9;
 for(let j=0;j<NC;j++){for(let i=0;i<NC;i++){const xa=x0+i*CELL,za=z0+j*CELL;const h00=H(i,j),h10=H(i+1,j),h01=H(i,j+1),h11=H(i+1,j+1);
   ymin=Math.min(ymin,h00);ymax=Math.max(ymax,h00);
   const s=-(za+CELL/2),dd=Math.abs(xa+CELL/2-roadX(za+CELL/2));
   groundColor(xa+1.5,za+1.5,h00,s,dd,cc);mb.tri([xa,h00,za],[xa,h01,za+CELL],[xa+CELL,h10,za],cc.slice(),MAT.ground,[xa,-50,za]);
   groundColor(xa+3.5,za+3.5,h11,s,dd,cc);mb.tri([xa+CELL,h10,za],[xa,h01,za+CELL],[xa+CELL,h11,za+CELL],cc.slice(),MAT.ground,[xa,-50,za]);}
  if(j%6===5)yield;}
 T.ymin=ymin-2;T.ymax=ymax+60;mb.smooth(.86,0,mb.a.length/12);
 // --- الطريق ---
 const rl=[roadX(z0),roadX(z1)];const near=Math.min(Math.abs(rl[0]-(x0+x1)/2),Math.abs(rl[1]-(x0+x1)/2));
 if(near<TILE*.9+16&&z0<140){
  const ja=Math.ceil(z0/3),jb=Math.ceil(z1/3)-1;let n=0;
  for(let j=ja;j<=jb;j++){const zA=j*3,zB=zA+3;if(zA>140)break;const xa=roadX(zA),xb=roadX(zB),ya=roadY(zA)+.045,yb=roadY(zB)+.045;
   const HW_=roadHW(zA+1.5),Q=(o0,o1,c,m,dy)=>{dy=dy||0;mb.quad([xa+o0,ya+dy,zA],[xa+o1,ya+dy,zA],[xb+o1,yb+dy,zB],[xb+o0,yb+dy,zB],c,m,[xa,ya-9,zA]);};
   const s=-zA,city=(()=>{const k=Math.floor(s/BLK);const bb=k>=0?blockInfo(k):null;return bb&&bb.kind==='city'&&Math.abs(s-bb.sc)<bb.hl;})();
   const asph=mixc(col('#303236'),col('#3b3d41'),vnoise(j*.7,3,SEED));
   if(!closedAt(s)){Q(-HW_-SHOULDER,-HW_,'#6d6a63',MAT.ground);Q(HW_,HW_+SHOULDER,'#6d6a63',MAT.ground);Q(-HW_,HW_,asph,MROAD);
    Q(-HW_+.35,-HW_+.5,'#dcdcd4',MLINE,.05);Q(HW_-.5,HW_-.35,'#dcdcd4',MLINE,.05);
    {const nl=Math.max(1,Math.round(laneNf(s)));if(nl>1){Q(-.22,-.1,'#e8c840',MLINE,.05);Q(.1,.22,'#e8c840',MLINE,.05);if(((j%3)+3)%3===0)for(let i=1;i<nl;i++){const o=HW_/nl*i;Q(o-.08,o+.08,'#e8e8e0',MLINE,.05);Q(-o-.08,-o+.08,'#e8e8e0',MLINE,.05);}}else if(((j%3)+3)%3===0)Q(-.08,.08,'#e8e0a0',MLINE,.05);}}
   if(city){for(const sg of[-1,1]){const a=sg*(HW_+SHOULDER),b2=sg*(HW_+SHOULDER+3.4);Q(Math.min(a,b2),Math.max(a,b2),'#9c9a94',MAT.wall,.14);
     mb.quad([xa+Math.min(a,b2),ya+.14,zA],[xa+Math.min(a,b2),ya,zA],[xb+Math.min(a,b2),yb,zB],[xb+Math.min(a,b2),yb+.14,zB],'#7d7b76',MAT.wall,[xa+a*3,ya,zA]);}}
   if(++n%8===0)yield;}
  // أعمدة كهرباء وعواكس
  for(let zz=Math.ceil(z0/60)*60;zz<z1;zz+=60){if(zz>140)break;const xr=roadX(zz),y=roadY(zz),s=-zz;if(flatK(s)>.6&&s>0)continue;const PX=roadHW(zz)+SHOULDER+3;mb.box(xr+PX,y+4.5,zz,.22,9,.22,'#5a4a3a',MAT.flat);mb.box(xr+PX,y+8.6,zz,.12,.14,2.6,'#5a4a3a',MAT.flat);T.cols.push({t:'c',x:xr+PX,z:zz,r:.3});}
  for(let zz=Math.ceil(z0/24)*24;zz<z1;zz+=24){if(zz>140)break;const xr=roadX(zz),y=roadY(zz);for(const sg of[-1,1]){const x=xr+sg*(roadHW(zz)+SHOULDER+.6);mb.box(x,y+.45,zz,.1,.9,.1,'#ddd',MAT.flat);mb.box(x,y+.8,zz,.11,.15,.11,'#d33',[.5,.8,0]);}}
  for(let zz=Math.ceil(z0/150)*150;zz<z1;zz+=150){if(zz>140)break;const xr=roadX(zz),y=roadY(zz),h2=hash2(zz,5,SEED)/4294967296;if(-zz<0)continue;const sg=h2<.5?-1:1;const HWx=roadHW(zz)+SHOULDER;
   if(h2<.4){mb.box(xr+sg*(HWx+6.5),y+2.2,zz,.2,4.4,.2,'#555',MAT.metal);mb.box(xr+sg*(HWx+6.5),y+5.4,zz,.2,2.6,7,pick(rng,['#2a5b9a','#c0392b','#d9a21f','#1d6f42']),MAT.flat);mb.box(xr+sg*(HWx+6.5),y+5.4,zz,.25,2.0,6.2,'#e8e4d8',MAT.flat);}
   else if(h2<.7){mb.box(xr+sg*(HWx+.8),y+.9,zz,.08,1.8,.08,'#666',MAT.metal);mb.box(xr+sg*(HWx+.8),y+1.9,zz,.06,.7,.7,'#e0a030',MAT.flat);}
   else{for(let g=-4;g<=4;g++)mb.box(xr+sg*(HWx+.2),y+.55,zz+g*2,.1,.35,2,'#9aa0a6',MAT.metal);}}
  // لافتة كيلومترات كل 1000م
  for(let s=Math.ceil(-z1/1000)*1000;s<-z0;s+=1000){if(s<=0)continue;const zz=-s,xr=roadX(zz),y=roadY(zz);mb.box(xr-8,y+1.3,zz,.15,2.6,.15,'#555',MAT.flat);mb.box(xr-8,y+2.6,zz,.12,.9,2.4,'#1d6f42',[.3,.6,0]);}
 }
 yield;
 // --- المواقع ---
 if(ix===-1&&iz===0)buildGarage(T,mb,rng);
 const sA=Math.max(0,-z1),sB=Math.max(0,-z0);const kA=Math.floor(sA/BLK),kB=Math.floor(sB/BLK);
 for(let k=Math.max(0,kA-2);k<=kB+2;k++){const b=blockInfo(k);if(b.kind==='none')continue;if((k<kA||k>kB)&&b.kind!=='detour')continue;const F=blockFeatures(k);
  for(let q=0;q<F.length;q++){const f=F[q];if(f.cx<x0||f.cx>=x1||f.cz<z0||f.cz>=z1)continue;const fr=mulberry(hash2(k,q,SEED+9));const fid=id+':'+k+'.'+q;
   if(f.t==='gas')buildGas(T,mb,f,fr);else if(f.t==='dealer')buildDealer(T,mb,f,fr,fid);else if(f.t==='ruins')buildRuins(T,mb,f,fr,fid);else if(f.t==='abgas')buildAbGas(T,mb,f,fr,fid);else if(VARB[f.t])VARB[f.t](T,mb,f,fr,fid);
   else if(f.t==='house')buildHouse(T,mb,f.x,f.z,f.w,f.d,f.h,f.fs,fr);else if(f.t==='bldg')buildBldg(T,mb,f.x,f.z,f.w,f.d,f.h,f.fs,fr);
   else if(f.t==='shop')buildShop(T,mb,f.x,f.z,f.w,f.d,f.h,f.fs,pick(fr,['#d9c7a3','#c9d3d6','#e3c8b0']),pick(fr,['#2a7fb8','#c0392b','#d9a21f']),fr,'shop');
   else if(f.t==='lamp')buildLamp(T,mb,f.x,f.z,f.sg);
   else if(f.t==='walker')addNpc(T,{kind:'walker',x:f.x,z:f.z,y:roadY(f.z),home:[f.x,f.z],shirt:pick(fr,SHIRTS),pants:pick(fr,PANTS),skin:pick(fr,SKINS),hair:pick(fr,['#222','#3a2a1a','#6a5030'])});
   yield;}}
 // --- أحداث الطريق ---
 if(!lod&&z0<-300&&Math.abs(roadX(z0+TILE/2)-(x0+TILE/2))<42){const ev=mulberry(hash2(ix,iz,SEED+77));
  const m3=biomeMix(-(z0+TILE/2))[3];
  if(m3>.3)for(let zz=Math.ceil(z0/4)*4;zz<z1;zz+=4){if(flatK(-zz)>.5)continue;const xr=roadX(zz),y=roadY(zz);for(const sg of[-1,1]){const x=xr+sg*(roadHW(zz)+SHOULDER+.9);mb.box(x,y+.55,zz,.12,.28,4.05,'#b9bcbf',MAT.metal);if(zz%8===0)mb.box(x,y+.33,zz,.14,.66,.14,'#666',MAT.metal);}}
  for(let zz=Math.ceil(z0/60)*60;zz<z1;zz+=60){if(flatK(-zz)>.6||flatK(-zz+60)>.6)continue;const xa=roadX(zz)+roadHW(zz)+SHOULDER+3,xb=roadX(zz-60)+roadHW(zz-60)+SHOULDER+3,ya=roadY(zz)+8.5,yb=roadY(zz-60)+8.5,zm=zz-30,ym=(ya+yb)/2-.9;
   for(const dy of[0,.25])for(const sw of[0,1]){const P=[[xa,ya-dy,zz],[(xa+xb)/2,ym-dy,zm],[xb,yb-dy,zz-60]];for(let k=0;k<2;k++){const A=P[k],B2=P[k+1];const q=[[A[0],A[1],A[2]],[B2[0],B2[1],B2[2]],[B2[0],B2[1]-.05,B2[2]],[A[0],A[1]-.05,A[2]]];if(sw)q.reverse();mb.quad(q[0],q[1],q[2],q[3],'#111',MAT.flat);}}}
  if(ev()<.06&&flatK(-z0)<.4){const zc=z0+25+ev()*50,xr=roadX(zc),y=roadY(zc),sg=ev()<.5?-1:1;
   for(let i=0;i<2;i++)T.inter.push({kind:'spawn-car',id:id+':acc'+i,type:pick(ev,['sedan','suv','pickup','hatch','van']),paint:'#777',variant:'wreck',x:xr+sg*(roadHW(zc)+1.6+i*1.3),z:zc+i*6-2,yaw:(sg>0?.2:-.2)+ev()*.5,price:0,cond:.1+ev()*.2,fuel:ev()*5});
   for(let i=0;i<6;i++){const cz=zc+9+i*2.6,cxx=xr+sg*(4-i*.55);mb.cone(cxx,y+.05,cz,.22,.7,7,'#ff6a00',MAT.flat);mb.cyl('y',cxx,y+.42,cz,.15,.1,7,'#f5f5f0',MAT.flat);}
   for(let i=0;i<9;i++)mb.box(xr+(ev()-.5)*6,y+.08,zc+(ev()-.5)*14,.2+ev()*.6,.12,.2+ev()*.5,pick(ev,['#222','#3a3a3a','#6a1a1a']),MAT.flat);
   mb.quad([xr-2,y+.05,zc+4],[xr+sg*2,y+.05,zc+4],[xr+sg*2,y+.05,zc+20],[xr-2,y+.05,zc+20],'#1b1b1d',MAT.road,[0,-5,zc]);
   T.smokers=(T.smokers||[]).concat([{x:xr+sg*1.4,y:y+1.2,z:zc}]);
   T.items.push({id:id+':acl',item:pick(ev,['jerrycan','parts','food','water','money']),n:1,x:xr+sg*4,z:zc-4});}
  else if(ev()<.3&&flatK(-z0)<.4){const zc=z0+15+ev()*70,xr=roadX(zc),sg=ev()<.5?-1:1,cxm=xr+sg*(20+ev()*8),ym=terrainH(cxm,zc);
   for(let i=0;i<2;i++)mb.gable(cxm+i*4.2,ym,zc+i*2,2.8,1.7,3.2,pick(ev,['#c9783a','#3a6fb0','#7a8a3a']),MAT.flat,'#e0d5bf');
   mb.cyl('y',cxm+2,ym+.08,zc+4.5,.55,.16,9,'#3a3a3a',MAT.flat);mb.box(cxm+2,ym+.35,zc+4.5,.35,.4,.35,'#ff9a2a',MAT.emit);
   for(let i=0;i<3;i++)mb.box(cxm+.5+i*1.3,ym+.2,zc+5.6,.9,.22,.22,'#4a3322',MAT.flat);
   T.smokers=(T.smokers||[]).concat([{x:cxm+2,y:ym+.8,z:zc+4.5,fire:true}]);
   T.items.push({id:id+':cmp',item:pick(ev,['food','water','jerrycan','tools']),n:1,x:cxm+3.5,z:zc+3});}}
 // --- النباتات ---
 const sMid=-(z0+TILE/2),dom=biomeAt(sMid),dens=[10,10,lod?30:70,18][dom]*(lod?.6:1);
 for(let n=0;n<dens;n++){const x=x0+rng()*TILE,z=z0+rng()*TILE;const xr=roadX(z),d=Math.abs(x-xr),s=-z,y=terrainH(x,z);const w=biomeMix(s);const bd=w[3]>.5?3:w[2]>.5?2:w[1]>.5?1:0;
  if(d<12||detourNear(x,z)||flatK(s)>.5||(ix===-1&&iz===0&&Math.hypot(x-GARAGE.cx,z-GARAGE.cz)<30))continue;if(y-roadY(z)>45)continue;
  const sc=.8+rng()*.7;const lodN=lod?1:0;let r=.4;
  if(bd===2){if(rng()<.65)pine(mb,x,y,z,sc,lodN);else broad(mb,x,y,z,sc,lodN,pick(rng,['#4a7a35','#3d6a30','#5a8a3a']));}
  else if(bd===1){const q=rng();if(q<.4)cactus(mb,x,y,z,sc);else if(q<.45)palm(mb,x,y,z,sc);else if(q<.8){rockM(mb,x,y,z,sc,'#a89572');r=.8*sc;}else bush(mb,x,y,z,sc*.8,'#8a8a50');}
  else if(bd===3){const q=rng();if(q<.45){rockM(mb,x,y,z,sc*(1+rng()*2),pick(rng,['#756f66','#6a645b']));r=1.4;}else pine(mb,x,y,z,sc*.9,lodN);}
  else{const q=rng();if(q<.4)broad(mb,x,y,z,sc,lodN,pick(rng,['#6a8a3a','#7a9a40']));else if(q<.7)bush(mb,x,y,z,sc,'#6a8040');else{rockM(mb,x,y,z,sc*.6,'#8c8776');r=.5;}}
  if(d<240)T.cols.push({t:'c',x,z,r});if(n%25===24)yield;}
 // جلب أغراض متفرقة قرب الطريق
 if(!lod&&rng()<.22){const z=z0+rng()*TILE,xr=roadX(z),x=xr+(rng()<.5?-1:1)*(8+rng()*6);if(flatK(-z)<.5)T.items.push({id:id+':r',item:pick(rng,['jerrycan','food','water','parts','money','money']),n:1,x,z});}
 // سيارة مهجورة عشوائية على جانب الطريق
 if(!lod&&rng()<.07&&flatK(-z0)<.4&&z0<-300){const z=z0+10+rng()*80,xr=roadX(z),sgn=rng()<.5?-1:1;
  T.inter.push({kind:'spawn-car',id:id+':ab',type:pick(rng,['sedan','suv','pickup','hatch','van','classic','truck']),paint:'#777',variant:'wreck',x:xr+sgn*(roadHW(z)+SHOULDER+2.2),z,yaw:roadHeading(z)+(rng()<.5?0:PI)+(rng()-.5)*.5,price:0,cond:.15+rng()*.3,fuel:rng()*10});}
 T.mesh=mb.finish(R.gl,undefined,[T.x0,T.z0]);T.tris=T.mesh.n/3;return T;}

/* ================= إدارة البث ================= */
const STREAM={R:4,keep:6,hi:2,budget:4.5};
function tileAt(x,z){return WLD.tiles.get(tkey(Math.floor(x/TILE),Math.floor(z/TILE)));}
function streamUpdate(px,pz,fast){
 const cx=Math.floor(px/TILE),cz=Math.floor(pz/TILE);
 // إزالة البعيد
 for(const[k,t]of WLD.tiles){if(Math.max(Math.abs(t.ix-cx),Math.abs(t.iz-cz))>STREAM.keep){freeMesh(t.mesh);WLD.tiles.delete(k);}}
 const t0=performance.now(),budget=fast?1e9:STREAM.budget;
 for(;;){
  if(!WLD.gen){ // اختيار الأقرب غير المحمّل أو القابل للترقية
   let best=null,bd=1e9;
   for(let dz=-STREAM.R;dz<=STREAM.R;dz++)for(let dx=-STREAM.R;dx<=STREAM.R;dx++){const ix=cx+dx,iz=cz+dz,d=Math.max(Math.abs(dx),Math.abs(dz))+Math.hypot(dx,dz)*.01;const t=WLD.tiles.get(tkey(ix,iz));
    const lod=Math.max(Math.abs(dx),Math.abs(dz))>STREAM.hi?1:0;
    if(!t||(t.lod===1&&lod===0)){const sc=d-(t?.5:0);if(sc<bd){bd=sc;best={ix,iz,lod};}}}
   if(!best)return;WLD.gen=tileGen(best.ix,best.iz,best.lod);WLD.genInfo=best;}
  const r=WLD.gen.next();
  if(r.done){const T=r.value;const old=WLD.tiles.get(T.key);if(old)freeMesh(old.mesh);WLD.tiles.set(T.key,T);WLD.gen=null;if(WLD.onTile)WLD.onTile(T,!!old);}
  if(performance.now()-t0>budget)return;}}
/* ---- فحوصات التصادم والإرتفاع ---- */
function nearTiles(x,z,fn){const cx=Math.floor(x/TILE),cz=Math.floor(z/TILE);for(let a=-1;a<=1;a++)for(let b=-1;b<=1;b++){const t=WLD.tiles.get(tkey(cx+a,cz+b));if(t)fn(t);}}
function floorAt(x,z,y){let best=null;nearTiles(x,z,t=>{for(const f of t.floors)if(x>f.x0&&x<f.x1&&z>f.z0&&z<f.z1)best=f.y;});return best;}
function groundAt(x,z){const f=floorAt(x,z);return f!==null?f:groundY(x,z);}
// دفع دائرة خارج العوائق. يعيد {x,z,hit}
const _col={x:0,z:0,hit:false,nx:0,nz:0};
function pushCircle(x,z,r,y,out){out=out||_col;out.hit=false;out.nx=0;out.nz=0;
 nearTiles(x,z,t=>{for(const c of t.cols){
  if(c.t==='c'){const dx=x-c.x,dz=z-c.z,d=Math.hypot(dx,dz),m=r+c.r;if(d<m){const k=d>1e-4?(m-d)/d:0;if(d<1e-4){x+=m;}else{x+=dx*k;z+=dz*k;}out.hit=true;out.nx+=dx;out.nz+=dz;}}
  else{if(y!==undefined&&(y>c.y1+.2||y+1.7<c.y0))continue;const nx=clamp(x,c.x0,c.x1),nz=clamp(z,c.z0,c.z1);let dx=x-nx,dz=z-nz,d2=dx*dx+dz*dz;
   if(d2<r*r){if(d2>1e-8){const d=Math.sqrt(d2),k=(r-d)/d;x+=dx*k;z+=dz*k;out.nx+=dx;out.nz+=dz;}
    else{const l=x-c.x0,rr=c.x1-x,u=z-c.z0,v=c.z1-z,m=Math.min(l,rr,u,v);if(m===l){x=c.x0-r;out.nx-=1;}else if(m===rr){x=c.x1+r;out.nx+=1;}else if(m===u){z=c.z0-r;out.nz-=1;}else{z=c.z1+r;out.nz+=1;}}out.hit=true;}}}});
 out.x=x;out.z=z;return out;}
// تقاطع قطعة مستقيمة (كاميرا) مع الصناديق: يعيد أصغر t في [0,1] أو 1
function segHit(ax,ay,az,bx,by,bz){let best=1;nearTiles(ax,az,t=>{for(const c of t.cols){if(c.t!=='b')continue;
  let t0=0,t1=1;const dx=bx-ax,dy=by-ay,dz=bz-az;
  const sl=(a,d,mn,mx)=>{if(Math.abs(d)<1e-9)return a>=mn&&a<=mx;let u0=(mn-a)/d,u1=(mx-a)/d;if(u0>u1){const q=u0;u0=u1;u1=q;}if(u0>t0)t0=u0;if(u1<t1)t1=u1;return t0<=t1;};
  if(sl(ax,dx,c.x0-.25,c.x1+.25)&&sl(ay,dy,c.y0-.25,c.y1+.25)&&sl(az,dz,c.z0-.25,c.z1+.25)&&t0<best&&t0>=0)best=t0;}});return best;}
/* ---- قص الإطار المرئي (Frustum culling) ---- */
const FR=new Float32Array(24);
function frustumUpdate(m){const p=[[m[3]+m[0],m[7]+m[4],m[11]+m[8],m[15]+m[12]],[m[3]-m[0],m[7]-m[4],m[11]-m[8],m[15]-m[12]],[m[3]+m[1],m[7]+m[5],m[11]+m[9],m[15]+m[13]],[m[3]-m[1],m[7]-m[5],m[11]-m[9],m[15]-m[13]],[m[3]+m[2],m[7]+m[6],m[11]+m[10],m[15]+m[14]],[m[3]-m[2],m[7]-m[6],m[11]-m[10],m[15]-m[14]]];
 for(let i=0;i<6;i++){const l=Math.hypot(p[i][0],p[i][1],p[i][2]);for(let j=0;j<4;j++)FR[i*4+j]=p[i][j]/l;}}
function inFrustum(cx,cy,cz,r){for(let i=0;i<6;i++){if(FR[i*4]*cx+FR[i*4+1]*cy+FR[i*4+2]*cz+FR[i*4+3]<-r)return false;}return true;}
function drawWorld(){const gl=R.gl;let n=0;
 for(const t of WLD.tiles.values()){const cx=(t.x0+t.x1)/2,cz=(t.z0+t.z1)/2,cy=(t.ymin+t.ymax)/2;if(!inFrustum(cx,cy,cz,Math.hypot(TILE/2,TILE/2,(t.ymax-t.ymin)/2)))continue;R.draw(t.mesh);n++;}
 return n;}

/* ================= المرحلة 4أ: الحالة، الإدخال، فيزياء السيارة، الكاميرا، الطقس، المرور ================= */
const B={P1:0,P2:1,P3:2,P4:3,A1:4,B1:5,A2:6,B2:7,M1:8,M2:9,S1:10,S2:11,U:12,D:13,L:14,R:15,H:16,TP:17};
let HV={w:1280,h:720,ox:0,oy:0,sc:1};
const SPL={regs:null,car:null,cam:null,_l:false,_r:false,
 info(){let regs=null;try{if(window.GigenLite&&GigenLite.split){const q=GigenLite.split();if(q&&q.active&&q.n>=2&&(q.mode==='h'||q.mode==='v'))regs=q.regions.slice(0,2).map(r=>({x:r.x*1280,y:r.y*720,w:r.w*1280,h:r.h*720,slot:r.slot!==undefined?r.slot:r.player,name:r.name}));}
  else if(LOBBY.split&&LOBBY.split!=='off'){const gp=(navigator.getGamepads&&navigator.getGamepads())||[],ix=[];for(let i=0;i<gp.length;i++)if(gp[i]&&gp[i].connected!==false)ix.push(i);
   if(ix.length>=2)regs=LOBBY.split==='h'?[{x:0,y:0,w:1280,h:360,slot:ix[0]},{x:0,y:360,w:1280,h:360,slot:ix[1]}]:[{x:0,y:0,w:640,h:720,slot:ix[0]},{x:640,y:0,w:640,h:720,slot:ix[1]}];}}catch(e){}
  return S.screen==='play'?regs:null;},
 mx(v,ax){if(!this.car)return v;return(v+(ax==='x'?this.car.x:this.car.z))/2;},
 name(i){try{if(window.GigenLite&&GigenLite.names){const n=GigenLite.names();if(n&&n[i])return n[i];}}catch(e){}return 'اللاعب '+(i+1);},
 place(p,c1){const yaw=c1?c1.yaw:(p.yaw||0),k=Math.cos(yaw),s=Math.sin(yaw),x0=c1?c1.x:p.x,z0=c1?c1.z:p.z,c=this.car;c.x=x0+5*k;c.z=z0-5*s;c.y=groundAt(c.x,c.z)+.3;c.yaw=yaw;c.speed=0;for(const q of['vx','vz','vy','wy'])if(c[q]!==undefined)c[q]=0;this.cam=null;},
 spawn(p,c1){const t=c1&&CAR_TYPES[c1.type]&&!/giant/.test(c1.type)?c1.type:'sedan',pal=CAR_COLORS[t]||CAR_COLORS.sedan,x0=c1?c1.x:p.x,z0=c1?c1.z:p.z;
  const c=makeCar({type:t,paint:pal[1]||pal[0],x:x0+5,z:z0,yaw:c1?c1.yaw:(p.yaw||0),owned:false,cond:1,fuel:90,engine:1});c.battery=true;c.batCharge=1;c.engineHP=1;c.bodyHP=1;c.engineOn=true;c.eng=(c1&&c1.eng)||'v6';c._p2=true;S.cars.push(c);S.spawned[c.id]=1;this.car=c;this.place(p,c1);},
 update(dt,p,c1){if(!this.regs){if(this.car){const i=S.cars.indexOf(this.car);if(i>=0)S.cars.splice(i,1);if(S.cur>i)S.cur--;this.car=null;this.cam=null;}return;}
  if(!this.car||S.cars.indexOf(this.car)<0)this.spawn(p,c1);const c=this.car;
  const gps=(navigator.getGamepads&&navigator.getGamepads())||[],g=gps[this.regs[1].slot];let thr=0,brk=0,st=0,hand=false;
  if(g){const bv=i=>{const b=g.buttons&&g.buttons[i];return b?(b.value>0?b.value:(b.pressed?1:0)):0;};thr=bv(7);brk=bv(5);let ax=(g.axes&&g.axes[0])||0;if(Math.abs(ax)<.15)ax=0;st=ax||(bv(15)>.5?1:bv(14)>.5?-1:0);hand=bv(2)>.5;
   const l=bv(4)>.5;if(l&&!this._l)c.lights=!c.lights;this._l=l;const rs=bv(3)>.5;if(rs&&!this._r)this.place(p,c1);this._r=rs;}
  c.engineOn=true;if(c.fuel<12)c.fuel=c.st.fuel;this.thr=thr;stepCar(c,dt,{throttle:thr,brake:brk,steer:st,hand});carEffects(c,dt,false);
  const ox=c1?c1.x:p.x,oz=c1?c1.z:p.z;if(Math.hypot(c.x-ox,c.z-oz)>380){this.place(p,c1);toast('رجعت سيارة اللاعب الثاني بجانبك (بعدتم كثير)',4);}
  const m=carModel(c),sp=Math.abs(c.speed),bd=8+Math.max(0,m.dims.L-4.5)*.8+sp*.05,fx=Math.sin(c.yaw),fz=Math.cos(c.yaw),tx=c.x-fx*bd,tz=c.z-fz*bd,ty=Math.max(groundAt(tx,tz)+1.2,c.y+2.4+(m.dims.H||1.5)*.35);
  if(!this.cam)this.cam={x:tx,y:ty,z:tz,tx:c.x,ty:c.y+1.2,tz:c.z,fov:62,near:.3};const q=this.cam,k=Math.min(1,dt*5);q.x+=(tx-q.x)*k;q.y+=(ty-q.y)*k;q.z+=(tz-q.z)*k;q.tx=c.x+fx*6;q.ty=c.y+1.3;q.tz=c.z+fz*6;q.fov=62+Math.min(18,sp*.12);}
};
function drawHUDSplit(r){const car=curCar(),inCar=S.player.inCar>=0&&car,W=r.w,H=r.h,k=Math.max(.9,Math.min(1.25,W/800));
 const hh=Math.floor(S.hour)%24,mm=Math.floor((S.hour%1)*60),pd=n=>(n<10?'0':'')+n;
 txt(AR(Math.round(S.money))+' ريال',W-12,20,Math.round(18*k),'#ffd166','right','700');
 txt(AR(String(hh%12||12))+':'+AR(pd(mm))+(hh>=12?' م':' ص'),W-12,44,Math.round(15*k),'#e6eef5','right','600');
 const bw=Math.round(86*k),bx=12;let by=H-96*k;for(const[lb,v,c]of[['الراحة',1-S.fatigue,'#5ccf8a'],['الطعام',1-S.hunger,'#e8b84a'],['الماء',1-S.thirst,'#5aa7e8']]){txt(lb,bx+bw+50*k,by+5,Math.round(12*k),'#cfd8e0','right','600');bar(bx,by,bw,Math.round(9*k),clamp(v,0,1),c);by+=22*k;}
 const pr=(S.prompts||[]).slice(0,H<400?2:3);let py=H-18*k;for(let i=pr.length-1;i>=0;i--){const q=pr[i];ctx.font='600 '+Math.round(16*k)+'px '+FONT;const w=ctx.measureText(q.text).width+Math.round(96*k);const cx=W-14-w/2;rrect(cx-w/2,py-17*k,w,34*k,17*k,'rgba(8,12,18,.7)');chip(q.btn,cx+w/2-24*k,py);txt(q.text,cx+w/2-60*k,py+1,Math.round(16*k),'#fff','right','600');py-=40*k;}
 let ty=70*k;for(const m of S.msgs.slice(-2)){ctx.font='700 '+Math.round(16*k)+'px '+FONT;const w=ctx.measureText(m.msg).width+30;rrect(W/2-w/2,ty-15*k,w,30*k,15*k,'rgba(8,12,18,.72)');txt(m.msg,W/2+w/2-15,ty+1,Math.round(16*k),'#ffd166','right','700');ty+=36*k;}
 if(inCar&&S.cam.mode==='cockpit')drawCluster(car);
 else if(inCar){const kmh=Math.round(Math.abs(car.speed)*3.6);txt(String(kmh),W-70*k,H-50*k,Math.round(38*k),'#fff','center','800');txt('km/h',W-70*k,H-24*k,Math.round(13*k),'#9fc4dc','center','700');}}
function renderSplit(){const gl=R.gl,sx=R.W/1280,sy=R.H/720,regs=SPL.regs,cams=[CAMV,SPL.cam||CAMV];
 for(let i=0;i<2;i++){const r=regs[i];R.vport={x:Math.round(r.x*sx),y:Math.round(r.y*sy),w:Math.round(r.w*sx),h:Math.round(r.h*sy)};renderScene(ENVC,cams[i]);r.vpm=R.vpAbs.slice();r.prj=R.proj.slice();}
 R.vport=null;gl.disable(gl.SCISSOR_TEST);ctx.drawImage(R.cv,0,0,1280,720);
 {const r=regs[0],sc=Math.min(r.w/1280,r.h/720),ox=(r.w-1280*sc)/2,oy=(r.h-720*sc)/2,sv=[R.vpAbs,R.proj];ctx.save();ctx.beginPath();ctx.rect(r.x,r.y,r.w,r.h);ctx.clip();ctx.translate(r.x+ox,r.y+oy);ctx.scale(sc,sc);
  R.vpAbs=r.vpm;R.proj=r.prj;
  if(S.menu||S.work||S.anim||S.sleeping){HV={w:r.w,h:r.h,ox:ox,oy:oy,sc:sc};drawDetourHUD();drawJobHUD();drawHUD();}
  else{ctx.setTransform(1,0,0,1,0,0);ctx.beginPath();ctx.rect(r.x,r.y,r.w,r.h);ctx.save();ctx.translate(r.x,r.y);HV={w:r.w,h:r.h,ox:0,oy:0,sc:1};drawHUDSplit(r);ctx.restore();}
  R.vpAbs=sv[0];R.proj=sv[1];HV={w:1280,h:720,ox:0,oy:0,sc:1};ctx.restore();}
 {const r=regs[1],c=SPL.car;ctx.save();ctx.beginPath();ctx.rect(r.x,r.y,r.w,r.h);ctx.clip();if(c){const cx=r.x+r.w/2,by=r.y+r.h-14;ctx.fillStyle='rgba(8,12,18,.62)';ctx.fillRect(cx-120,by-70,240,64);
  txt(String(Math.round(Math.abs(c.speed)*3.6)),cx-14,by-44,30,'#fff','center','800');txt('km/h',cx+34,by-40,13,'#9fc4dc','center','700');txt(SPL.name(1),cx,by-20,14,'#9fc4dc','center','700');bar(cx-100,by-12,200,6,Math.max(0,Math.min(1,c.fuel/c.st.fuel)),'#ffd166');}ctx.restore();}
 ctx.save();ctx.fillStyle='rgba(0,0,0,.85)';const a=regs[0],b2=regs[1];if(Math.abs(a.y-b2.y)>1)ctx.fillRect(0,b2.y-2,1280,4);else ctx.fillRect(b2.x-2,0,4,720);ctx.restore();}
const IN={b:new Array(18).fill(false),e:new Array(18).fill(false),v:new Array(18).fill(0),ax:[0,0,0,0],n:0,mu:0,md:0,ml:0,mr:0,_t:{u:0,d:0,l:0,r:0},_h:{u:0,d:0,l:0,r:0}};
function dzone(v){const a=Math.abs(v);return a<.15?0:Math.sign(v)*(a-.15)/.85;}
function pollInput(dt){
 const gps=(navigator.getGamepads&&navigator.getGamepads())||[];let g=null,n=0;
 for(let i=0;i<gps.length;i++){const p=gps[i];if(p&&p.connected!==false){n++;if(!g)g=p;}}
 IN.n=n;if(SPL.regs){const gs=gps[SPL.regs[0].slot];if(gs&&gs.connected!==false)g=gs;}
 for(let i=0;i<18;i++){const bt=g&&g.buttons&&g.buttons[i];const val=bt?(bt.value!==undefined&&bt.value>0?bt.value:(bt.pressed?1:0)):0;const p=bt?(bt.pressed||val>.55):false;IN.e[i]=p&&!IN.b[i];IN.b[i]=p;IN.v[i]=p?Math.max(val,.0):val;}
 if(IN.e[B.P1]){if(S.t-(S._p1t||-9)<.4)IN.e[B.P1]=false;else S._p1t=S.t;}
 IN.ax=g?[dzone(g.axes[0]||0),dzone(g.axes[1]||0),dzone(g.axes[2]||0),dzone(g.axes[3]||0)]:[0,0,0,0];
 const want={u:IN.b[B.U]||IN.ax[1]<-.6,d:IN.b[B.D]||IN.ax[1]>.6,l:IN.b[B.L]||IN.ax[0]<-.6,r:IN.b[B.R]||IN.ax[0]>.6};
 for(const k of['u','d','l','r']){let fire=false;if(want[k]){if(IN._h[k]===0){fire=true;IN._h[k]=1;IN._t[k]=.32;}else{IN._t[k]-=dt;if(IN._t[k]<=0){fire=true;IN._t[k]=.11;}}}else IN._h[k]=0;IN['m'+k]=fire?1:0;}
 IN.any=false;for(let i=0;i<18;i++)if(IN.e[i])IN.any=true;}

/* ================= الحالة العامة ================= */
const S={screen:'boot',paused:false,t:0,hour:7.2,day:1,money:650,inv:{food:1,water:1},fatigue:.12,hunger:.12,thirst:.12,
 player:{x:0,y:0,z:0,yaw:0,speed:0,phase:0,inCar:-1,vy:0,crouch:0},cars:[],carSeq:1,cur:-1,taken:{},spawned:{},dist:0,
 W:{hour:7,cloud:.25,rain:0,fog:0,sand:0,wet:0,time:0,kind:'clear',next:90,tc:.25,tr:0,tf:0,ts:0},
 cam:{mode:'chase',yaw:0,pitch:.25,yawOff:0,pitchOff:0,idle:0,x:0,y:2,z:0,baseYaw:0,look:0,lookP:0,fov:62,init:false,shake:0},
 menu:null,work:null,anim:null,prompts:[],msgs:[],fx:{crash:0,horn:0,skid:0,start:0},blink:0,sleeping:null,tutorial:0,
 traffic:[],walkTimer:0,quality:1,lights:false,autosave:20,statsTime:0,tips:{},objective:0};
function toast(msg,dur){S.msgs.push({t:dur||3.5,msg});if(S.msgs.length>4)S.msgs.shift();}
const ITEMS={food:{n:'طعام',price:15,color:'#d9a441'},water:{n:'ماء',price:6,color:'#4aa3e0'},jerrycan:{n:'جالون وقود (١٠ لتر)',price:42,color:'#c0392b'},battery:{n:'بطارية',price:180,color:'#2c3e50'},
 tire:{n:'إطار احتياطي',price:220,color:'#222'},parts:{n:'قطع غيار',price:350,color:'#7f8c8d'},tools:{n:'صندوق أدوات',price:120,color:'#e67e22'},money:{n:'مال',price:0,color:'#27ae60'}};
function addItem(inv,k,n){inv[k]=(inv[k]||0)+n;if(inv[k]<=0)delete inv[k];}

/* ================= السيارات ================= */
function makeCar(o){
 const T=CAR_TYPES[o.type];const cond=o.cond===undefined?.7:o.cond;const wreck=o.variant==='wreck';
 const c={id:o.id||('c'+(S.carSeq++)),type:o.type,paint:o.paint,variant:o.variant,x:o.x,z:o.z,y:groundAt(o.x,o.z),yaw:o.yaw||0,pitch:0,roll:0,vx:0,vz:0,yawRate:0,speed:0,steer:0,steerIn:0,spin:0,
  engineOn:false,battery:!o.noBattery,batCharge:o.noBattery?0:(wreck?.15:.85),fuel:o.fuel===undefined?T.st.fuel*.4:o.fuel,engineHP:o.engine!==undefined?o.engine:Math.min(1,cond+.15),
  tires:[0,1,2,3].map(i=>(o.flat&&o.flat[i])?0:(wreck?.35+cond*.3:.55+cond*.45)),bodyHP:cond,hood:0,door:0,trunk:0,hoodT:0,doorT:0,trunkT:0,lights:false,owned:!!o.owned,price:o.sale?o.price:0,sale:!!o.sale,
  storage:{},eng:o.eng||(wreck?pickEngine(o.type,Math.random):'stock'),spinR:0,leanV:0,lean2V:0,h:0,hv:0,ax:0,susp:[0,0,0,0],sv:[0,0,0,0],clutchHP:Math.min(1,(wreck?.2:.55)+cond*(wreck?.5:.45)),shockHP:Math.min(1,(wreck?.25:.5)+cond*(wreck?.6:.5)),rpm:0,ai:null,smoke:0,vol:0,bump:0,lean:0,lean2:0,sy:0};
 if(wreck)c.engineHP=Math.min(c.engineHP,.2+cond*.5);
 c.model=getCarModel(c.type,c.paint,c.variant);c.T=T;c.st=T.st;return c;}
function cw(c,lx,lz){const s=Math.sin(c.yaw),k=Math.cos(c.yaw);return[c.x+lx*k+lz*s,c.z-lx*s+lz*k];}
function carModel(c){return c.model||(c.model=getCarModel(c.type,c.paint,c.variant));}
function carWheelbaseInfo(c){const d=carModel(c).dims;return d;}
const _pc={x:0,z:0,hit:false,nx:0,nz:0};
function surfaceGrip(c){const ROAD_HW=roadHW(c.z);const d=Math.abs(c.x-roadX(c.z));let g=1;
 if(d>ROAD_HW+SHOULDER){const b=biomeAt(-c.z);g=[.72,.6,.7,.65][b];}else if(d>ROAD_HW)g=.9;
 g*=1-.4*S.W.wet*(d<ROAD_HW+SHOULDER?1:.6);return g;}
function stepCar(c,dt,inp){
 const m=carModel(c),dm=m.dims,st=c.st;const fx=Math.sin(c.yaw),fz=Math.cos(c.yaw),lx=Math.cos(c.yaw),lz=-Math.sin(c.yaw);
 let vF=c.vx*fx+c.vz*fz,vL=c.vx*lx+c.vz*lz;
 const tireAvg=(c.tires[0]+c.tires[1]+c.tires[2]+c.tires[3])/4;let flats=0;for(const t of c.tires)if(t<=.02)flats++;
 const grip=surfaceGrip(c)*st.grip*(.55+.45*tireAvg)*(1-flats*.14);
 const on=c.engineOn&&c.fuel>0;
 const power=on?(.28+.72*c.engineHP):0;
 let a=0;const maxv=st.max*(.55+.45*c.engineHP)*(1-flats*.12);
 let thr=inp.throttle||0,brk=inp.brake||0;
 if(on&&thr>0){const f=1-Math.pow(clamp(vF/maxv,0,1),2.4);a+=st.acc*power*thr*f*(vF<-.3?2.2:1)*(0.55+.45*clamp(grip,0,1));}
 if(brk>0){if(vF>.8)a-=st.br*brk*clamp(grip,.4,1.2);else if(on){const f=1-Math.pow(clamp(-vF/(maxv*.25),0,1),2);a-=st.acc*.6*power*brk*f;}else a-=st.br*brk*.5*sign(vF);}
 if(!(thr>0)&&!(brk>0)){a-=sign(vF)*Math.min(Math.abs(vF)/dt*.5,(on?.9:.5)+.0);}
 if(inp.hand)a-=sign(vF)*Math.min(Math.abs(vF)/dt*.5,st.br*.9);
 a-=sign(vF)*(.012*9.8+.00055*vF*vF);
 const slope=Math.sin(c.pitch);a-=9.8*slope*.95;
 if(on)c.fuel=Math.max(0,c.fuel-dt*(st.cons/100)*(Math.abs(vF)+3)*(.4+Math.max(thr,.15)*1.4)*.0011*8);
 vF+=a*dt;
 // التوجيه
 const sp=Math.abs(vF);const maxSteer=.62/(1+Math.pow(sp/13,1.35));
 c.steerIn+=(clamp(inp.steer||0,-1,1)-c.steerIn)*Math.min(1,dt*(sp>1?7:11));
 const steerAng=-c.steerIn*maxSteer;c.steer=steerAng;
 const L=Math.max(2,dm.wheelbase);let yrT=vF/L*Math.tan(steerAng)*-1*-1;
 yrT=(vF/L)*Math.tan(-steerAng)*-1; // الانعطاف إلى اليمين عند ميل العصا يميناً: اليمين = -x => دوران yaw سالب
 yrT=-(vF/L)*Math.tan(c.steerIn*maxSteer);
 yrT*=clamp(grip*.9+.15,.35,1.1);
 c.yawRate+=(yrT-c.yawRate)*Math.min(1,dt*(inp.hand?3:8));
 const oldYaw=c.yaw;c.yaw+=c.yawRate*dt;
 // سرعة جانبية (انزلاق)
 const nfx=Math.sin(c.yaw),nfz=Math.cos(c.yaw),nlx=Math.cos(c.yaw),nlz=-Math.sin(c.yaw);
 let gk=(inp.hand?1.6:7.5)*clamp(grip,.25,1.3);
 // إعادة ربط السرعة بالاتجاه الجديد: السرعة تحتفظ بقوتها ثم يبدأ الاحتكاك الجانبي
 vL=c.vx*nlx+c.vz*nlz;const vFn=c.vx*nfx+c.vz*nfz;
 let vF2=vFn+(vF-(c.vx*fx+c.vz*fz));
 vL-=vL*Math.min(1,gk*dt);
 c.vx=vF2*nfx+vL*nlx;c.vz=vF2*nfz+vL*nlz;
 if(c.fx!==undefined)c.fx=0;
 c.speed=vF2;
 const aLong=a;
 c.slip=Math.abs(vL);
 // الحركة
 let px=c.x+c.vx*dt,pz=c.z+c.vz*dt;
 // تصادم مع الثابت
 const hwR=dm.W*.46;let impact=0,inx=0,inz=0;
 for(const off of[dm.L*.33,0,-dm.L*.33]){const cxp=px+off*Math.sin(c.yaw),czp=pz+off*Math.cos(c.yaw);
  const r=pushCircle(cxp,czp,hwR,c.y,_pc);if(r.hit){const dx=r.x-cxp,dz=r.z-czp;px+=dx;pz+=dz;const l=Math.hypot(r.nx,r.nz)||1;inx=r.nx/l;inz=r.nz/l;
   const vn=c.vx*inx+c.vz*inz;if(vn<0){impact=Math.max(impact,-vn);c.vx-=(1.28)*vn*inx;c.vz-=(1.28)*vn*inz;c.vx*=.94;c.vz*=.94;}}}
 if(impact>1.2)carDamage(c,impact,off0(c,inx,inz));
 c.x=px;c.z=pz;
 c.spin+=vF2/dm.wr*dt;
 // الارتفاع والميلان
 const hw=dm.hw*.8;const f=cw(c,0,dm.frontZ),rr=cw(c,0,dm.rearZ),lf=cw(c,hw,0),rt=cw(c,-hw,0);
 const yF=groundAt(f[0],f[1]),yR=groundAt(rr[0],rr[1]),yL=groundAt(lf[0],lf[1]),yRt=groundAt(rt[0],rt[1]);
 const tp=Math.atan2(yF-yR,Math.max(1,dm.frontZ-dm.rearZ)),tr=Math.atan2(yL-yRt,hw*2),ty=(yF+yR)/2;
 const k=Math.min(1,dt*(c.y-ty>.5?30:16));c.y+=(ty-c.y)*k;c.pitch+=(tp-c.pitch)*Math.min(1,dt*12);c.roll+=(tr-c.roll)*Math.min(1,dt*12);
 // حركة الجسم: ميل عند التسارع والانعطاف + اهتزاز الطريق
 c.lean+=(clamp(-aLong*.008,-.05,.05)-c.lean)*Math.min(1,dt*6);
 c.lean2+=(clamp(c.yawRate*vF2*.0042,-.09,.09)-c.lean2)*Math.min(1,dt*6);
 const rough=(Math.abs(c.x-roadX(c.z))>ROAD_HW+SHOULDER)?.07:.012;c.bump=(vnoise(c.z*.7+c.x*.3,c.spin*.0,SEED)-.5)*rough*Math.min(1,Math.abs(vF2)/12)*2;
 c.vis={pitch:c.pitch+c.lean,roll:c.roll+c.lean2,y:c.y+c.bump};
 c.rpm=Math.abs(vF2);
 // أبواب وغطاء المحرك (حركات)
 c.hood+=(c.hoodT-c.hood)*Math.min(1,dt*4);c.door+=(c.doorT-c.door)*Math.min(1,dt*5);c.trunk+=(c.trunkT-c.trunk)*Math.min(1,dt*4);
 return impact;}
function off0(c,nx,nz){const fx=Math.sin(c.yaw),fz=Math.cos(c.yaw);return nx*fx+nz*fz;}
let _vibT=0;
function gigVib(ms,inten){const now=performance.now();if(now-_vibT<140)return;_vibT=now;try{if(window.GigenLite&&GigenLite.vibrate)GigenLite.vibrate(Math.round(ms),Math.round(inten));else if(navigator.vibrate)navigator.vibrate(Math.round(ms));}catch(e){}}
function carDamage(...a){const c=a[0],imp=a[1];if(imp>1.2&&c===curCar()&&S.player.inCar>=0)gigVib(clamp(70+imp*30,60,600),clamp(70+imp*16,60,255));return carDamage0(...a);}
function carDamage0(c,imp,frontDot){
 const dmg=clamp((imp-2.5)/30,0,.5);c.bodyHP=Math.max(0,c.bodyHP-dmg*.8);c.shockHP=Math.max(0,(c.shockHP===undefined?1:c.shockHP)-dmg*.25);
 if(frontDot<-.3&&imp>8)c.engineHP=Math.max(0,c.engineHP-dmg*.4);
 if(imp>24){const i=Math.floor(Math.random()*4);c.tires[i]=Math.max(0,c.tires[i]-dmg*.3);}
 if(c===curCar()){S.cam.shake=Math.max(S.cam.shake,clamp(imp/14,.1,1));S.fx.crash=Math.max(S.fx.crash,clamp(imp/12,.15,1));if(imp>6&&window.GigenLite&&GigenLite.vibrate)try{GigenLite.vibrate(clamp(imp*12,40,300));}catch(e){}}}
function curCar(){return S.cur>=0?S.cars[S.cur]:null;}
// تصادم سيارة بسيارة (دوائر)
function carVsCar(a,b){const da=carModel(a).dims,db=carModel(b).dims;const ra=da.W*.46,rb=db.W*.46;
 const pa=[-da.L*.3,0,da.L*.3],pb=[-db.L*.3,0,db.L*.3];let hit=false;
 for(const oa of pa)for(const ob of pb){const ax=a.x+oa*Math.sin(a.yaw),az=a.z+oa*Math.cos(a.yaw),bx=b.x+ob*Math.sin(b.yaw),bz=b.z+ob*Math.cos(b.yaw);
  const dx=bx-ax,dz=bz-az,d=Math.hypot(dx,dz),m=ra+rb;if(d<m&&d>1e-4){const nx=dx/d,nz=dz/d,pen=m-d;const ma=a.st.mass,mb=b.st.mass,tot=ma+mb;
   a.x-=nx*pen*mb/tot;a.z-=nz*pen*mb/tot;b.x+=nx*pen*ma/tot;b.z+=nz*pen*ma/tot;
   const rv=(b.vx-a.vx)*nx+(b.vz-a.vz)*nz;if(rv<0){const j=-(1.35)*rv/(1/ma+1/mb);a.vx-=j*nx/ma;a.vz-=j*nz/ma;b.vx+=j*nx/mb;b.vz+=j*nz/mb;hit=true;
    const imp=-rv;if(imp>1.5){carDamage(a,imp*mb/tot*1.4,off0(a,nx,nz));carDamage(b,imp*ma/tot*1.4,off0(b,-nx,-nz));}}}}
 return hit;}

/* ================= الطقس والوقت ================= */
function updateTime(dt){
 const W=S.W;S.hour+=dt*(24/1200);if(S.hour>=24){S.hour-=24;S.day++;}W.hour=S.hour;W.time+=dt;
 W.next-=dt;
 if(W.next<=0){const s=-(S.player.z);const b=biomeAt(s);const r=Math.random();let k;
  if(r<.34)k='clear';else if(r<.55)k='cloudy';else if(r<.72)k='rain';else if(r<.8)k='storm';else if(r<.9)k='fog';else k=(b===1?'sand':'cloudy');
  W.kind=k;W.next=70+Math.random()*130;
  const T={clear:[.15,0,0,0],cloudy:[.7,0,0,0],rain:[.9,.55,0,0],storm:[1,1,.05,0],fog:[.6,0,.85,0],sand:[.5,0,.1,.9]}[k];W.tc=T[0];W.tr=T[1];W.tf=T[2];W.ts=T[3];}
 const r=Math.min(1,dt*.25);W.cloud+=(W.tc-W.cloud)*r*.7;W.rain+=(W.tr-W.rain)*r;W.fog+=(W.tf-W.fog)*r*.6;W.sand+=(W.ts-W.sand)*r*.6;
 W.wet+=(W.rain>.05?dt*.05*(.4+W.rain):-dt*.006);W.wet=clamp(W.wet,0,1);}
function weatherName(){const W=S.W;if(W.sand>.35)return'عاصفة رملية';if(W.fog>.35)return'ضباب';if(W.rain>.7)return'أمطار غزيرة';if(W.rain>.15)return'أمطار خفيفة';if(W.cloud>.55)return'غائم';return'مشمس';}
function periodName(h){return h<4.5?'ليل':h<6?'فجر':h<11?'صباح':h<14?'ظهر':h<17?'عصر':h<19?'غروب':'ليل';}
function isNight(){return S.hour>=19.3||S.hour<5;}
function fmtClock(h){let hh=Math.floor(h),mm=Math.floor((h-hh)*60);const ap=hh>=12?'م':'ص';let h12=hh%12;if(h12===0)h12=12;return AR(h12)+':'+AR(String(mm).padStart(2,'0'))+' '+ap;}
function AR(s){return String(s).replace(/[0-9]/g,d=>'٠١٢٣٤٥٦٧٨٩'[d]);}

/* ================= اللاعب على قدميه ================= */
function stepPlayer(dt,canMove){
 const p=S.player,cm=S.cam;
 let mx=0,mz=0,sp=0;
 if(canMove){const ax=IN.ax[0],ay=IN.ax[1];const mag=Math.min(1,Math.hypot(ax,ay));
  if(mag>0){const fy=cm.yaw;const fx=Math.sin(fy),fz=Math.cos(fy);
   // العصا: ay<0 = للأمام ، ax>0 = يمين
   mx=fx*(-ay)+(-Math.cos(fy))*ax;mz=fz*(-ay)+(Math.sin(fy))*ax;
   const l=Math.hypot(mx,mz)||1;mx/=l;mz/=l;sp=mag*(IN.b[B.B1]?5.2:2.3)*(1-S.fatigue*.25);}}
 const tvx=mx*sp,tvz=mz*sp;p.vx=(p.vx||0)+(tvx-(p.vx||0))*Math.min(1,dt*10);p.vz=(p.vz||0)+(tvz-(p.vz||0))*Math.min(1,dt*10);
 let nx=p.x+p.vx*dt,nz=p.z+p.vz*dt;
 const r=pushCircle(nx,nz,.38,p.y,_pc);nx=r.x;nz=r.z;
 // سيارات كعوائق
 for(let i=0;i<S.cars.length;i++){const c=S.cars[i];if((i===S.cur&&p.inCar>=0)||i===p.inside)continue;const d=carModel(c).dims;if(Math.abs(c.x-nx)>d.L||Math.abs(c.z-nz)>d.L)continue;
  // مستطيل موجّه
  const dx=nx-c.x,dz=nz-c.z,lx=dx*Math.cos(c.yaw)-dz*Math.sin(c.yaw),lz=dx*Math.sin(c.yaw)+dz*Math.cos(c.yaw);
  const hx=d.hw+.1,hzz=d.L/2*.96;if(Math.abs(lx)<hx+.38&&Math.abs(lz)<hzz+.38&&Math.abs(c.doorT)<.2||(c.doorT>=.2&&false)){const ox=hx+.38-Math.abs(lx),oz=hzz+.38-Math.abs(lz);
   if(ox<oz){const sx=sign(lx)*ox;nx+=sx*Math.cos(c.yaw);nz+=-sx*Math.sin(c.yaw);}else{const sz=sign(lz)*oz;nx+=sz*Math.sin(c.yaw);nz+=sz*Math.cos(c.yaw);}}}
 p.x=nx;p.z=nz;
 const gy=groundAt(p.x,p.z);if(gy>p.y-.6){p.y+=(gy-p.y)*Math.min(1,dt*14);}else{p.vy-=22*dt;p.y+=p.vy*dt;if(p.y<gy){p.y=gy;p.vy=0;}}
 if(Math.abs(p.y-gy)<.02)p.vy=0;
 const spd=Math.hypot(p.vx,p.vz);p.speed=spd;
 if(spd>.2){const ty=Math.atan2(p.vx,p.vz);p.yaw+=angDiff(p.yaw,ty)*Math.min(1,dt*12);p.phase+=dt*(4+spd*1.6);}
}
/* ================= الكاميرا ================= */
const CAMV={x:0,y:0,z:0,tx:0,ty:0,tz:0,fov:62,near:.25};
function updateCamera(dt){
 const cm=S.cam,p=S.player,car=curCar();const rs=-IN.ax[2],rv=IN.ax[3];const menuOpen=!!S.menu;
 const inCar=p.inCar>=0&&car;
 if(!cm.init){cm.yaw=p.yaw;cm.baseYaw=p.yaw;cm.init=true;cm.x=p.x;cm.y=p.y+2;cm.z=p.z-3;}
 if(!inCar){ // ===== مشي =====
  if(!menuOpen){cm.yaw+=rs*2.7*dt;cm.fp=clamp((cm.fp||0)-rv*1.6*dt,-1.2,1.2);}
  const bob=Math.sin((p.phase||0)*1)*.025*Math.min(1,(p.speed||0)/3);
  const ex=p.x,ey=p.y+(p.inside>=0?1.52:1.66)+bob,ez=p.z;cm.x=ex;cm.y=ey;cm.z=ez;const cf=Math.cos(cm.fp);
  CAMV.x=ex;CAMV.y=ey;CAMV.z=ez;CAMV.tx=ex+Math.sin(cm.yaw)*cf;CAMV.ty=ey+Math.sin(cm.fp);CAMV.tz=ez+Math.cos(cm.yaw)*cf;CAMV.fov=p.inside>=0?80:78;CAMV.near=p.inside>=0?.08:.2;
  cm.baseYaw=cm.yaw;cm.yawOff=0;
 }else{
  const m=carModel(car),d=m.dims;
  if(cm.mode==='cockpit'){ // ===== داخل السيارة =====
   if(!menuOpen){cm.look=clamp(cm.look+rs*2.6*dt,-2.1,2.1);cm.lookP=clamp(cm.lookP-rv*1.6*dt,-.6,.7);}
   if(Math.abs(rs)<.1&&Math.abs(rv)<.1){cm.look*=Math.exp(-dt*3.2);cm.lookP*=Math.exp(-dt*3.2);}
   const v=car.vis||{pitch:0,roll:0,y:car.y};
   const e=m.eye;const s=Math.sin(car.yaw),k=Math.cos(car.yaw);
   const ex=car.x+e[0]*k+e[2]*s,ez=car.z-e[0]*s+e[2]*k;let ey=v.y+e[1]+Math.sin(v.pitch)*e[2];
   {const fx2=Math.sin(car.yaw),fz2=Math.cos(car.yaw);let gy=groundAt(ex,ez);for(const [a,b] of [[1.8,0],[3.5,0],[1.2,1.3],[1.2,-1.3],[0,1.6],[0,-1.6],[-1.5,0]]){gy=Math.max(gy,groundAt(ex+fx2*a+fz2*b,ez+fz2*a-fx2*b));}ey=Math.max(ey,gy+.7);}
   const yaw=car.yaw+cm.look+cm.shake*Math.sin(S.t*55)*.01;const pit=cm.lookP+v.pitch*.6;
   const sh=cm.shake;
   CAMV.x=ex+(sh?Math.sin(S.t*47)*sh*.02:0);CAMV.y=ey+(sh?Math.sin(S.t*53)*sh*.02:0);CAMV.z=ez;
   CAMV.tx=CAMV.x+Math.sin(yaw)*Math.cos(pit);CAMV.ty=CAMV.y+Math.sin(pit);CAMV.tz=CAMV.z+Math.cos(yaw)*Math.cos(pit);
   CAMV.fov=82+Math.min(8,Math.abs(car.speed)*.12);CAMV.near=.15;
   cm.yaw=car.yaw+cm.look;cm.x=CAMV.x;cm.y=CAMV.y;cm.z=CAMV.z;
  }else{ // ===== خارجية: مطاردة =====
   const spd=Math.abs(car.speed);
   if(!menuOpen){cm.yawOff+=rs*2.6*dt;cm.pitchOff=clamp(cm.pitchOff+rv*1.6*dt,-.12,.85);}
   if(Math.abs(rs)<.1&&Math.abs(rv)<.1)cm.idle+=dt;else cm.idle=0;
   if(cm.idle>1.1&&spd>2.5){cm.yawOff*=Math.exp(-dt*2.2);cm.pitchOff*=Math.exp(-dt*1.6);}
   // اتجاه القاعدة يتبع السيارة بنعومة (يمنع القفز عند الانزلاق/التصادم)
   const tgt=(car.speed<-2.5)?car.yaw+PI:car.yaw;cm.baseYaw=(car.speed<-2.5)?cm.baseYaw+angDiff(cm.baseYaw,tgt)*Math.min(1,dt*2.2):tgt;
    // كاميرا مثبتة على السيارة: مسافة وارتفاع وزاوية ثابتة، لا تتأثر بالميلان أو القفزات
    const yaw=cm.baseYaw+cm.yawOff,pit=.17,dist=d.L*.92+3.4,hgt=d.H*.52+.55;
    const tx=car.x,tz=car.z,ty=car.y+hgt;
    const cp=Math.cos(pit);let dx=-Math.sin(yaw)*cp*dist,dy=Math.sin(pit)*dist,dz=-Math.cos(yaw)*cp*dist;
    let ex=tx+dx,ey=ty+dy,ez=tz+dz;const t=segHit(tx,ty,tz,ex,ey,ez);if(t<1){const kk=Math.max(.1,t-.05);ex=tx+dx*kk;ey=ty+dy*kk;ez=tz+dz*kk;}
    const gg=groundAt(ex,ez)+.4;if(ey<gg)ey=gg;
    cm.x=ex;cm.y=ey;cm.z=ez;
    CAMV.x=cm.x+(cm.shake?Math.sin(S.t*49)*cm.shake*.06:0);CAMV.y=cm.y+(cm.shake?Math.sin(S.t*57)*cm.shake*.05:0);CAMV.z=cm.z;
    CAMV.tx=tx;CAMV.ty=ty-.15;CAMV.tz=tz;CAMV.fov=60;CAMV.near=.8;cm.yaw=yaw;
  }}
 cm.shake=Math.max(0,cm.shake-dt*2.4);
 // وقت النعاس: اهتزاز بسيط للكاميرا
 if(S.fatigue>.75){const k=(S.fatigue-.75)/.25;CAMV.y+=Math.sin(S.t*1.7)*.05*k;CAMV.tx+=Math.sin(S.t*1.1)*.4*k;}
}
/* ================= الجسيمات والمطر ================= */
const PT={a:new Float32Array(8*600),n:0,list:[],base:[0,0]};
function emit(x,y,z,vx,vy,vz,life,size,r,g,b,a,grow){if(PT.list.length>500)PT.list.shift();PT.list.push({x,y,z,vx,vy,vz,life,t:0,size,r,g,b,a,grow:grow||0});}
function updateParticles(dt){let n=0;const L=PT.list;PT.base=[Math.round(CAMV.x/256)*256,Math.round(CAMV.z/256)*256];for(let i=L.length-1;i>=0;i--){const p=L[i];p.t+=dt;if(p.t>=p.life){L.splice(i,1);continue;}p.x+=p.vx*dt;p.y+=p.vy*dt;p.z+=p.vz*dt;p.vx*=1-dt*.6;p.vz*=1-dt*.6;}
 for(const p of L){if(n>=598)break;const k=p.t/p.life,o=n*8;PT.a[o]=p.x-PT.base[0];PT.a[o+1]=p.y;PT.a[o+2]=p.z-PT.base[1];PT.a[o+3]=p.size*(1+p.grow*k);PT.a[o+4]=p.r;PT.a[o+5]=p.g;PT.a[o+6]=p.b;PT.a[o+7]=p.a*(1-k);n++;}PT.n=n;}
const RAIN={a:new Float32Array(7*2*900)};
function drawRain(cx,cy,cz,E){const W=S.W;const cnt=Math.floor(900*W.rain*S.quality);if(cnt<4)return;let o=0;const t=S.t;const car=curCar();const wind=.12;
 const sv=(S.player.inCar>=0&&car)?car.speed:0;const fx=car?Math.sin(car.yaw):0,fz=car?Math.cos(car.yaw):0;
 for(let i=0;i<cnt;i++){const h1=hash2(i,1,9)/4294967296,h2=hash2(i,2,9)/4294967296,h3=hash2(i,3,9)/4294967296;
  const x=cx+(h1-.5)*46-fx*sv*.1,z=cz+(h2-.5)*46-fz*sv*.1;const ph=((h3-t*(1.6+h1*.6))%1+1)%1;const y=cy-8+ph*22;
  const len=.9+h2*.5;const a=.22+.18*h3;const dl=sv*.025;
  RAIN.a.set([x,y,z,.75,.8,.9,a,x+wind*len-fx*dl,y+len,z-fz*dl,.75,.8,.9,0],o);o+=14;}
 R.drawBasic(RAIN.a,o/7,R.gl.LINES);}

/* ================= المرحلة 4ب: التفاعل، الإصلاح، المتاجر، النوم، المرور، الحفظ ================= */
function tilesNear(x,z,fn){nearTiles(x,z,fn);}
function collectInter(x,z){const L={vendors:[],pumps:[],items:[]};tilesNear(x,z,t=>{
 for(const it of t.inter){if(it.kind==='vendor'||it.kind==='pump'){const d=Math.hypot(it.x-x,it.z-z);if(d<(it.r||3))(it.kind==='vendor'?L.vendors:L.pumps).push({it,d});}}
 for(const m of t.items){if(S.taken[m.id])continue;const d=Math.hypot(m.x-x,m.z-z);if(d<3.1)L.items.push({m,d});}});
 L.vendors.sort((a,b)=>a.d-b.d);L.pumps.sort((a,b)=>a.d-b.d);L.items.sort((a,b)=>a.d-b.d);return L;}
function nearestPart(x,z){let best=null;
 for(let i=0;i<S.cars.length;i++){const c=S.cars[i];if(Math.abs(c.x-x)>9||Math.abs(c.z-z)>9)continue;const m=carModel(c);
  const cand=[['door',cw(c,m.doorPos[0],m.doorPos[2]),2.7],['hood',cw(c,0,m.hoodPos[2]-.4),2.4],['trunk',cw(c,0,m.trunkPos[2]+.4),2.4]];
  for(const[k,p,th]of cand){const d=Math.hypot(p[0]-x,p[1]-z);if(d<th&&(!best||d<best.d))best={i,c,k,d};}}
 return best;}
function ownedNear(x,z,r){let b=-1,bd=r;for(let i=0;i<S.cars.length;i++){const c=S.cars[i];if(!c.owned)continue;const d=Math.hypot(c.x-x,c.z-z);if(d<bd){bd=d;b=i;}}return b;}
function nearPumpForCar(c){let r=null;tilesNear(c.x,c.z,t=>{for(const it of t.inter)if(it.kind==='pump'&&Math.hypot(it.x-c.x,it.z-c.z)<7.5)r=it;});return r;}
function canSleep(){if(!isNight())return'متاح فقط في الليل';const c=curCar()&&S.player.inCar>=0?curCar():null;
 if(c){if(Math.abs(c.speed)>.4)return'أوقف السيارة تماماً أولاً';if(c.engineOn)return'أطفئ المحرك أولاً (A2)';return true;}
 const i=ownedNear(S.player.x,S.player.z,6);if(i<0)return'اقترب من سيارتك أو ادخل إليها';if(S.cars[i].engineOn)return'أطفئ محرك السيارة أولاً';return true;}
/* ---- القوائم ---- */
function openMenu(m){m.sel=m.sel||0;m.build=m.build||(()=>[]);S.menu=m;}
function closeMenu(){const m=S.menu;S.menu=null;if(m&&m.onClose)m.onClose();}
function startWork(label,dur,fn){S.work={t:0,dur,label,fn};}
function repairMenu(i){const c=S.cars[i];c.hoodT=1;
 openMenu({type:'repair',title:'ورشة السيارة — '+c.T.ar,car:i,
  info:()=>[['المحرك',c.engineHP],['البطارية',c.battery?c.batCharge:0],['الوقود',c.fuel/c.st.fuel],['الهيكل',c.bodyHP]].concat(c.tires.map((t,k)=>['إطار '+['أمامي أيسر','أمامي أيمن','خلفي أيسر','خلفي أيمن'][k],t])),
  build:()=>{const inv=S.inv,L=[];
   L.push({t:c.battery?'إزالة البطارية':'تركيب البطارية',sub:c.battery?'ستعود للحقيبة':'تتطلب بطارية في الحقيبة ('+(inv.battery||0)+')',en:c.battery||inv.battery>0,
    fn:()=>startWork(c.battery?'جارٍ إزالة البطارية…':'جارٍ تركيب البطارية…',1.8,()=>{if(c.battery){qPush('battery',c.batCharge);c.battery=false;c.engineOn=false;addItem(inv,'battery',1);toast('تمت إزالة البطارية');}else{c.battery=true;c.batCharge=qPop('battery',.3+Math.random()*.6);addItem(inv,'battery',-1);toast('تم تركيب البطارية ✔');}})});
   L.push({t:'تعبئة وقود من الجالون',sub:'جالون وقود ١٠ لتر ('+(inv.jerrycan||0)+')',en:inv.jerrycan>0&&c.fuel<c.st.fuel-1,
    fn:()=>startWork('جارٍ التعبئة…',2,()=>{const add=Math.min(10,c.st.fuel-c.fuel);c.fuel+=add;addItem(inv,'jerrycan',-1);toast('أُضيف '+AR(Math.round(add))+' لتر');})});
   const worst=c.tires.indexOf(Math.min(...c.tires));
   L.push({t:'تغيير الإطار الأسوأ',sub:'يتطلب إطاراً + أدوات (إطار '+(inv.tire||0)+' / أدوات '+(inv.tools||0)+')',en:inv.tire>0&&inv.tools>0&&c.tires[worst]<.95,
    fn:()=>startWork('جارٍ تغيير الإطار…',2.4,()=>{c.tires[worst]=1;addItem(inv,'tire',-1);toast('تم تغيير الإطار ✔');})});
   L.push({t:'إصلاح المحرك',sub:'يتطلب قطع غيار + أدوات (قطع '+(inv.parts||0)+')',en:inv.parts>0&&inv.tools>0&&c.engineHP<.98,
    fn:()=>startWork('جارٍ إصلاح المحرك…',3,()=>{c.engineHP=Math.min(1,c.engineHP+.45);addItem(inv,'parts',-1);toast('تحسّنت حالة المحرك ✔');})});
   L.push({t:'فتح الصندوق وإدارة الأغراض',sub:'نقل الأغراض بين الحقيبة والسيارة',en:true,fn:()=>{closeMenuKeep();trunkMenu(i);}});
   L.push({t:'إغلاق',en:true,fn:()=>closeMenu()});return L;},
  onClose:()=>{c.hoodT=0;}});}
function closeMenuKeep(){const m=S.menu;S.menu=null;if(m&&m.type==='repair'){const c=S.cars[m.car];c.hoodT=0;}}
function trunkMenu(i){const c=S.cars[i];c.trunkT=1;
 openMenu({type:'trunk',title:'صندوق السيارة — '+c.T.ar,car:i,hint:'← وضع في الصندوق   → أخذ من الصندوق',
  build:()=>{const keys=[...new Set([...Object.keys(S.inv),...Object.keys(c.storage)])].filter(k=>k!=='money');
   const L=keys.map(k=>({t:ITEMS[k].n,sub:'الحقيبة: '+AR(S.inv[k]||0)+'   |   الصندوق: '+AR(c.storage[k]||0),en:true,key:k,fn:()=>{}}));
   L.push({t:'إغلاق الصندوق',en:true,fn:()=>closeMenu()});return L;},
  lr:(dir,it)=>{if(!it||!it.key)return;if(dir<0&&S.inv[it.key]>0){addItem(S.inv,it.key,-1);addItem(c.storage,it.key,1);}else if(dir>0&&c.storage[it.key]>0){addItem(c.storage,it.key,-1);addItem(S.inv,it.key,1);}},
  onClose:()=>{c.trunkT=0;}});}
function inventoryMenu(){openMenu({type:'inv',title:'الحقيبة',
 build:()=>{const L=Object.keys(S.inv).filter(k=>k!=='money').map(k=>({t:ITEMS[k].n+'  ×'+AR(S.inv[k]),sub:{food:'يخفف الجوع',water:'يروي العطش',jerrycan:'يُستخدم من قائمة إصلاح السيارة أو الآن لأقرب سيارة',battery:'يُركّب من قائمة الإصلاح',tire:'يُركّب من قائمة الإصلاح',parts:'لإصلاح المحرك',tools:'مطلوبة للإصلاح (لا تُستهلك)'}[k],en:k==='food'||k==='water'||k==='jerrycan',
  fn:()=>{if(k==='food'){addItem(S.inv,'food',-1);S.hunger=Math.max(0,S.hunger-.45);toast('أكلت — الجوع أقل');}else if(k==='water'){addItem(S.inv,'water',-1);S.thirst=Math.max(0,S.thirst-.55);toast('شربت ماء');}
   else if(k==='jerrycan'){const ci=ownedNear(S.player.x,S.player.z,5);if(ci<0){toast('اقترب من سيارتك');return;}const c=S.cars[ci];if(c.fuel>c.st.fuel-1){toast('الخزان ممتلئ');return;}const add=Math.min(10,c.st.fuel-c.fuel);c.fuel+=add;addItem(S.inv,'jerrycan',-1);toast('أُضيف '+AR(Math.round(add))+' لتر');}}}));
  if(!L.length)L.push({t:'الحقيبة فارغة',en:false,fn:()=>{}});L.push({t:'إغلاق',en:true,fn:()=>closeMenu()});return L;},
 info:()=>[['الطعام',1-S.hunger],['الماء',1-S.thirst],['الراحة',1-S.fatigue]]});}
function vendorInfoLine(kind){const s=-S.player.z;const g=nextPOI(s,'gas'),v=nextPOI(s,'village'),c=nextPOI(s,'city'),d=nextPOI(s,'dealer');
 const km=b=>b?AR(((b.sc-s)/1000).toFixed(1))+' كم':'—';const L=[];
 L.push('أقرب محطة وقود أمامك بعد '+km(g)+'.');if(v)L.push('قرية بعد '+km(v)+' على الطريق.');if(c)L.push('مدينة كبيرة بعد '+km(c)+' — الطريق إليها مستقيم.');if(d)L.push('معرض سيارات وورشة بعد '+km(d)+'.');
 L.push('الطقس غير مضمون هنا، لا تقود وأنت متعب.');L.push('بعض الأماكن المهجورة فيها قطع نادرة… وربما سيارة.');return L[Math.floor(Math.random()*L.length)];}
function vendorMenu(kind){
 const stock={shop:['food','water','jerrycan'],parts:['battery','tire','parts','tools','jerrycan','turbo_kit'].concat(Object.keys(ENGD).filter(k=>k!=='none').map(k=>'eng_'+k)),dealer:[]}[kind]||[];
 const greet={shop:'بقالة',parts:'محل سيارات — قطع غيار وورشة',dealer:'معرض السيارات'}[kind];
 openMenu({type:'vendor',kind,tab:0,title:greet,line:vendorInfoLine(kind),
  build:function(){const L=[];const m=S.menu;
   if(m.tab===0){
    if(kind==='dealer'){let any=false;for(let i=0;i<S.cars.length;i++){const c=S.cars[i];if(!c.sale||Math.hypot(c.x-S.player.x,c.z-S.player.z)>70)continue;any=true;
      L.push({t:'شراء: '+c.T.ar+' ('+AR(Math.round(c.bodyHP*100))+'٪ حالة)',sub:AR(c.price)+' ريال',en:S.money>=c.price,fn:()=>{S.money-=c.price;c.sale=false;c.owned=true;c.price=0;toast('اشتريت '+c.T.ar+' ✔');savePersist();}});}
     if(!any)L.push({t:'لا توجد سيارات معروضة',en:false,fn:()=>{}});}
    else for(const k of stock)L.push({t:ITEMS[k].n,sub:AR(ITEMS[k].price)+' ريال',en:k==='turbo_kit'||S.money>=ITEMS[k].price,fn:()=>{S.money=Math.max(0,S.money-ITEMS[k].price);addItem(S.inv,k,1);toast('اشتريت '+ITEMS[k].n);}});
     if(kind==='parts')for(const q of[10,100,1000,1000000])L.push({t:'طقم تيربو ×'+AR(q),sub:'شراء مباشر بدون حد',en:true,fn:()=>{S.money=Math.max(0,S.money-ITEMS.turbo_kit.price*q);addItem(S.inv,'turbo_kit',q);toast('أُضيف '+AR(q)+' طقم تيربو',4);savePersist();}});
    if(kind==='shop'||kind==='parts')jobEntries(L);
    if(kind==='parts'){const ci=ownedNear(S.player.x,S.player.z,25);if(ci>=0){const c=S.cars[ci];const cost=Math.round((1-c.engineHP)*900);L.push({t:'إصلاح محرك سيارتي بالكامل',sub:AR(cost)+' ريال',en:c.engineHP<.98&&S.money>=cost,fn:()=>{S.money-=cost;c.engineHP=1;toast('تم إصلاح المحرك ✔');}});}}
   }else{
    if(kind==='dealer'){const ci=ownedNear(S.player.x,S.player.z,45);if(ci>=0&&ci!==S.cur){const c=S.cars[ci];const price=Math.round(c.st.price*(.15+.5*(c.bodyHP+c.engineHP)/2));L.push({t:'بيع سيارتي: '+c.T.ar,sub:AR(price)+' ريال',en:true,fn:()=>{S.money+=price;S.cars.splice(ci,1);if(S.cur>ci)S.cur--;toast('بِعت السيارة');savePersist();}});}else L.push({t:'أحضر سيارتك قرب المعرض لبيعها (ولا تجلس فيها)',en:false,fn:()=>{}});}
    for(const k of Object.keys(S.inv)){if(k==='money')continue;const p=Math.max(1,Math.round(ITEMS[k].price*.4));L.push({t:'بيع '+ITEMS[k].n+' ×'+AR(S.inv[k]),sub:AR(p)+' ريال',en:true,fn:()=>{addItem(S.inv,k,-1);S.money+=p;}});}
    if(L.length===0)L.push({t:'لا شيء للبيع',en:false,fn:()=>{}});}
   L.push({t:'إنهاء',en:true,fn:()=>closeMenu()});return L;}});}
/* ---- ركوب / نزول ---- */
function enterCar(i){const c=S.cars[i];S.anim={t:0,dur:.9,kind:'enter',i};c.doorT=1;S.cur=i;S.player.x=cw(c,carModel(c).doorPos[0],carModel(c).doorPos[2])[0];S.player.z=cw(c,carModel(c).doorPos[0],carModel(c).doorPos[2])[1];}
function exitCar(){const c=curCar();if(!c)return;const m=carModel(c);const p=cw(c,m.doorPos[0]-.1,m.doorPos[2]);
 S.anim={t:0,dur:.8,kind:'exit',i:S.cur};c.doorT=1;c.engineOn=false;S.player.inCar=-1;S.player.x=p[0];S.player.z=p[1];S.player.y=groundAt(p[0],p[1]);S.player.yaw=c.yaw-PI/2;S.player.vx=0;S.player.vz=0;
 S.cam.mode='cockpit';S.cam.yaw=c.yaw-PI/2*0;S.cam.init=false;savePersist();}
function toggleEngine(c){
 if(c.engineOn){c.engineOn=false;toast('أُطفئ المحرك');return;}
 if(!c.battery){toast('لا توجد بطارية — افتح الغطاء وركّب بطارية');return;}
 if(c.batCharge<.05){toast('البطارية فارغة');return;}if(c.fuel<=.05){toast('لا يوجد وقود');return;}if(c.engineHP<.04){toast('المحرك معطّل — يحتاج إصلاحاً');return;}
 S.fx.start=1;c.starting=.9;}
/* ---- التحديث الرئيسي للتفاعل ---- */
function updateInteract(dt){
 const p=S.player,car=curCar();const inCar=p.inCar>=0&&car;S.prompts=[];
 // الرسوم المتحركة
 if(S.anim){const a=S.anim;a.t+=dt;const c=S.cars[a.i];if(c){if(a.kind==='enter'&&a.t>.55&&c.doorT){c.doorT=0;}
  if(a.kind==='enter'&&a.t>=a.dur){p.inCar=a.i;S.anim=null;S.cam.mode='cockpit';S.cam.baseYaw=c.yaw;S.cam.yawOff=0;S.cam.look=0;toast(c.engineOn?'':'اضغط A2 لتشغيل المحرك');}
  else if(a.kind==='exit'&&a.t>.6&&c.doorT){c.doorT=0;}
  if(a.kind==='exit'&&a.t>=a.dur)S.anim=null;}else S.anim=null;return;}
 if(S.work){const w=S.work;w.t+=dt;if(w.t>=w.dur){S.work=null;w.fn();}return;}
 if(S.sleeping)return;
 // قائمة مفتوحة
 if(S.menu){const m=S.menu;const L=m.build();if(m.sel>=L.length)m.sel=L.length-1;if(m.sel<0)m.sel=0;
  if(IN.mu)m.sel=(m.sel-1+L.length)%L.length;if(IN.md)m.sel=(m.sel+1)%L.length;
  if(m.type==='vendor'&&(IN.ml||IN.mr)){m.tab=m.tab?0:1;m.sel=0;}
  if(m.lr&&(IN.ml||IN.mr))m.lr(IN.ml?-1:1,L[m.sel]);
  if(IN.e[B.P1]){const it=L[m.sel];if(it&&it.en!==false)it.fn();}
  if(IN.e[B.P2]||(IN.e[B.P4]&&m.type==='inv'))closeMenu();return;}
 // ---- داخل السيارة ----
 if(inCar){
  const pump=nearPumpForCar(car);
  if(Math.abs(car.speed)<.3)S.prompts.push({btn:'A2',text:car.engineOn?'إيقاف المحرك':'تشغيل المحرك'});
   S.prompts.push({btn:'P1',text:'تكبيس الأنوار'});
  if(Math.abs(car.speed)<2.5)S.prompts.push({btn:'P2',text:'النزول من السيارة'});
  S.prompts.push({btn:'S2',text:S.cam.mode==='cockpit'?'كاميرا خارجية':'منظور السائق (داخل السيارة)'});
  if(Math.abs(car.speed)>6)S.prompts.push({btn:'M1',text:S.cruise?'إلغاء مثبّت السرعة':'مثبّت السرعة'});
  if(pump&&!car.engineOn&&Math.abs(car.speed)<.5)S.prompts.push({btn:'P3',text:'تعبئة الوقود (اضغط باستمرار)'});
  const cs=canSleep();if(isNight()&&Math.abs(car.speed)<.4)S.prompts.push({btn:'M1',text:cs===true?'نوم (إنزال المقعد)':'نوم — '+cs});
  if(IN.e[B.A2]&&Math.abs(car.speed)<.3)toggleEngine(car);
  if(IN.e[B.P2]&&Math.abs(car.speed)<2.5)exitCar();
  if(IN.e[B.P4])inventoryMenu();
  if(IN.e[B.S2]){S.cam.mode=S.cam.mode==='cockpit'?'chase':'cockpit';S.cam.look=0;S.cam.lookP=0;toast(S.cam.mode==='cockpit'?'منظور السائق':'كاميرا خارجية',1.6);}
  if(IN.e[B.A1]){car.lights=!car.lights;sigPush();toast(car.lights?'الأضواء شغّالة':'الأضواء مطفأة',1.5);}
  if(IN.e[B.S1]||IN.e[B.P1])sigPush();
  if(IN.e[B.M1]){if(Math.abs(car.speed)>6){S.cruise=S.cruise?0:1;S.cruiseV=car.speed;S.cruiseCar=car;toast(S.cruise?'🛣️ مثبّت السرعة: '+AR(Math.round(car.speed*3.6))+' كم/س':'أُلغي مثبّت السرعة',2.2);}else if(cs===true)startSleep();else toast(cs);}
  if(IN.b[B.P3]&&pump&&!car.engineOn&&Math.abs(car.speed)<.5){const cap=car.st.fuel;if(car.fuel<cap-.05&&S.money>0){const l=Math.min(7*dt,cap-car.fuel);const cost=l*3.5;if(S.money>=cost){car.fuel+=l;S.money-=cost;S.fx.fill=1;}}}
  return;}
 // ---- على القدمين ----
 const I=collectInter(p.x,p.z);const part=nearestPart(p.x,p.z);
 let p1=null,main=null;
 const dp=(part&&part.k==='door'&&!part.c.sale)?{text:'ركوب '+part.c.T.ar,fn:()=>enterCar(part.i)}:null;
 if(I.vendors.length){const v=I.vendors[0].it;main={text:{shop:'بقالة — التحدث مع البائع',parts:'محل سيارات — التحدث مع الميكانيكي',dealer:'معرض السيارات — التحدث مع صاحب المعرض'}[v.vk]||'التحدث',fn:()=>vendorMenu(v.vk)};}
 else if(I.items.length){const m=I.items[0].m;main={text:'التقاط '+ITEMS[m.item].n+(m.n>1?' ×'+AR(m.n):''),fn:()=>{S.taken[m.id]=1;if(m.item==='money'){const g=80+Math.floor(Math.random()*260);S.money+=g;toast('+'+AR(g)+' ريال');}else{addItem(S.inv,m.item,m.n);toast('أُضيف: '+ITEMS[m.item].n);}}};}
 else if(part&&part.k==='door'&&part.c.sale){main={text:'معروضة للبيع — '+AR(part.c.price)+' ريال (تحدث مع صاحب المعرض)',fn:()=>{}};}
 if(dp){p1=dp;if(main&&(I.vendors.length||I.items.length)){S.prompts.push({btn:'P2',text:main.text});if(IN.e[B.P2])main.fn();}}else p1=main;
 if(p1)S.prompts.push({btn:'P1',text:p1.text});
 if(part&&part.k==='hood'&&!part.c.sale)S.prompts.push({btn:'P3',text:'فحص وإصلاح المحرك'});
 if(part&&part.k==='trunk'&&!part.c.sale)S.prompts.push({btn:'P3',text:'فتح الصندوق'});
 if(I.pumps.length&&ownedNear(p.x,p.z,9)>=0&&!(part&&(part.k==='hood'||part.k==='trunk'))){S._pumpCar=ownedNear(p.x,p.z,9);S.prompts.push({btn:'P3',text:'تعبئة سيارتي (اضغط باستمرار)'});
  if(IN.b[B.P3]){const c=S.cars[S._pumpCar];if(c){const cap=c.st.fuel;if(c.fuel<cap-.05){const l=Math.min(7*dt,cap-c.fuel),cost=l*3.5;if(S.money>=cost){c.fuel+=l;S.money-=cost;S.fx.fill=1;}}}}}
 S.prompts.push({btn:'P4',text:'الحقيبة'});caravanInteract();
 const oc=ownedNear(p.x,p.z,6);if(isNight()&&oc>=0){const cs=canSleep();S.prompts.push({btn:'M1',text:cs===true?'نوم':'نوم — '+cs});if(IN.e[B.M1]){if(cs===true)startSleep();else toast(cs);}}
 if(p1&&!p1.hold&&IN.e[B.P1])p1.fn();
 if(p1&&p1.hold&&IN.b[B.P1]){const c=S.cars[S._pumpCar];if(c){const cap=c.st.fuel;if(c.fuel<cap-.05){const l=Math.min(7*dt,cap-c.fuel),cost=l*3.5;if(S.money>=cost){c.fuel+=l;S.money-=cost;S.fx.fill=1;}}}}
 if(IN.e[B.P3]&&part&&!part.c.sale){if(part.k==='hood')repairMenu(part.i);else if(part.k==='trunk')trunkMenu(part.i);}
 if(IN.e[B.P4])inventoryMenu();
}
function startSleep(){S.sleeping={t:0,dur:5.2,done:false};S.cam.mode=S.player.inCar>=0?'cockpit':S.cam.mode;toast('تنزل المقعد إلى وضع النوم…',2.5);}
function updateSleep(dt){const sl=S.sleeping;if(!sl)return;sl.t+=dt;
 if(sl.t>2.4&&!sl.done){sl.done=true;if(S.hour>=19.3)S.day++;S.hour=6.15;S.fatigue=0;S.hunger=Math.min(1,S.hunger+.14);S.thirst=Math.min(1,S.thirst+.14);savePersist();toast('استيقظت صباحاً — أنت مرتاح',3.5);}
 S.cam.lookP=sl.t<2.4?Math.min(.5,sl.t*.25):0;
 if(sl.t>=sl.dur)S.sleeping=null;}
function sleepFade(){const sl=S.sleeping;if(!sl)return 0;const t=sl.t;return t<1.6?t/1.6:t<3?1:Math.max(0,1-(t-3)/(sl.dur-3));}
/* ---- بقاء: تعب وجوع وعطش ---- */
function updateSurvival(dt){
 const k=1+S.hunger*.3+S.thirst*.3,fr=(S.hour<5?dt/420:dt/2100);S.fatigue=Math.min(1,S.fatigue+fr*k);S.hunger=Math.min(1,S.hunger+dt/2600);S.thirst=Math.min(1,S.thirst+dt/2000);
 S.micro=S.micro||0;S.microT=S.microT===undefined?8:S.microT;
 if(S.hunger>=.97||S.thirst>=.97){S.starveT=(S.starveT||0)+dt;if(S.starveT>12&&!S.tips.s1){S.tips.s1=1;toast('⚠️ أنت منهك من الجوع/العطش — كُل واشرب قبل ما تنهار',4);}
  if(S.starveT>30&&!S.collapse){S.collapse=4;S.starveT=0;const car=curCar();if(car){car.vx*=.2;car.vz*=.2;car.speed*=.2;}const fee=Math.min(S.money,Math.round(120+S.money*.08));S.money-=fee;S.hunger=Math.min(S.hunger,.55);S.thirst=Math.min(S.thirst,.55);S.fatigue=Math.max(0,S.fatigue-.25);S.tips.s1=0;S.collapseFee=fee;}}
 else S.starveT=Math.max(0,(S.starveT||0)-dt*2);
 if(S.collapse>0){S.collapse-=dt;if(S.collapse<=0){S.collapse=0;toast('استيقظت في المستوصف — دفعت '+AR(S.collapseFee||0)+' ريال. اهتم بنفسك!',4.5);savePersist();}}
 if(S.fatigue>.6&&!S.tips.f1){S.tips.f1=1;toast('بدأت تتعب… الأفضل تتوقف وتنام قريباً');}
 if(S.fatigue>.8&&!S.tips.f2){S.tips.f2=1;toast('⚠ تحذير: أنت منهك وقد تغفو أثناء القيادة!',5);}
 if(S.fatigue<.5){S.tips.f1=0;S.tips.f2=0;}
 if(S.micro>0)S.micro-=dt;
 if(S.fatigue>.88&&S.player.inCar>=0&&S.micro<=0){S.microT-=dt;if(S.microT<=0){S.micro=1.3;S.microT=5+Math.random()*7;S.fx.crash=Math.max(S.fx.crash,.0);toast('غفوت لحظة!',1.4);}}
 // بطارية السيارة وأضواؤها
 const c=curCar();if(c){if(c.engineOn){c.batCharge=Math.min(1,c.batCharge+dt*.01);}else if(c.lights){c.batCharge=Math.max(0,c.batCharge-dt*.01);if(c.batCharge<=0)c.lights=false;}
  if(c.starting){c.starting-=dt;if(c.starting<=0){c.starting=0;c.engineOn=true;c.batCharge=Math.max(0,c.batCharge-.015);}}}}
/* ================= المرور وذكاء الشخصيات ================= */
const TRAFFIC_TYPES=[['sedan',5],['hatch',3],['suv',3],['van',2],['pickup',3],['truck',2],['tanker',1],['bus',1],['sport',1],['classic',1]];
function pickTrafficType(){let t=0;for(const x of TRAFFIC_TYPES)t+=x[1];let r=Math.random()*t;for(const x of TRAFFIC_TYPES){r-=x[1];if(r<=0)return x[0];}return'sedan';}
function updateTraffic(dt){
 const p=S.player,car=curCar(),ref=(p.inCar>=0&&car)?car:p;const s0=-ref.z;const T=S.traffic;
 const city=(()=>{const k=Math.max(0,Math.floor(s0/BLK));const b=blockInfo(k);return b.kind==='city'&&Math.abs(s0-b.sc)<b.hl+200;})();
 const target=Math.round((city?9:5)*S.quality)+(S.W.rain>.5?-1:0);
 S.spawnT=(S.spawnT||0)-dt;
 if(T.length<target&&S.spawnT<=0&&s0>60){S.spawnT=2.5;const dir=Math.random()<.55?1:-1;
  const behind=Math.random()<.3;const ds=(behind?-1:1)*(dir>0?(behind?260:340):(behind?260:340))*(.85+Math.random()*.4);
  const sp=s0+ds;if(sp>20){const z=-sp,lane=dir>0?1:-1,x=roadX(z)+lane*2.3;const ok=tileAt(x,z)&&!closedAt(sp)&&!closedAt(sp+60)&&!closedAt(sp-60)&&!T.some(o=>Math.hypot(o.x-x,o.z-z)<40)&&!S.cars.some(o=>Math.hypot(o.x-x,o.z-z)<12);
   if(ok){const type=pickTrafficType();const tt=CAR_TYPES[type];const c=makeCar({type,paint:pick(Math.random,CAR_COLORS[type]),x,z,yaw:roadHeading(z)+(dir>0?0:PI),cond:.85,fuel:80});
    c.engineOn=true;c.owned=false;c.batCharge=1;const reckless=Math.random()<.12&&tt.kind==='pass'&&type!=='van';
    const base=tt.st.max*(.4+Math.random()*.2)*(city?.55:1);c.ai={dir,off:lane*2.3,speed:reckless?Math.min(tt.st.max*.9,base*1.6):base,over:false,overT:0,seed:Math.random()*10,weave:reckless?.7:0,reck:reckless,idleT:0};
    c.speed=c.ai.speed*.8;c.vx=Math.sin(c.yaw)*c.speed;c.vz=Math.cos(c.yaw)*c.speed;T.push(c);}}}
 for(let i=T.length-1;i>=0;i--){const c=T[i];const d=Math.hypot(c.x-ref.x,c.z-ref.z);if(d>650||!tileAt(c.x,c.z)){if(d>200||!tileAt(c.x,c.z)){T.splice(i,1);continue;}}
  const inp=trafficInput(c,dt);stepCar(c,dt,inp);
  if(c.bodyHP<.05||c.engineHP<.02){c.engineOn=false;}
  if(Math.random()<dt*.02&&c.ai.reck&&S.W.wet>.2){c.yawRate+=(Math.random()-.5)*1.6;}}
 // تصادمات: مرور مع اللاعب/الثابت/مرور
 for(let i=0;i<T.length;i++){const a=T[i];if(car&&Math.hypot(a.x-car.x,a.z-car.z)<14)carVsCar(a,car);
  for(let j=i+1;j<T.length;j++)if(Math.hypot(a.x-T[j].x,a.z-T[j].z)<14)carVsCar(a,T[j]);
  for(const o of S.cars)if(o!==car&&Math.hypot(a.x-o.x,a.z-o.z)<14)carVsCar(a,o);}}
function trafficInput(c,dt){const a=c.ai,dir=a.dir,lane=dir>0?1:-1;const fx=Math.sin(c.yaw),fz=Math.cos(c.yaw),lx=Math.cos(c.yaw),lz=-Math.sin(c.yaw);
 const want=a.over?-lane*2.3:lane*2.3;a.off+=(want-a.off)*Math.min(1,dt*.9);
 const look=clamp(9+Math.abs(c.speed)*.9,12,42);const zt=c.z-dir*look;const tx=roadX(zt)+a.off+(a.weave?Math.sin(S.t*.9+a.seed)*a.weave:0);
 const err=angDiff(c.yaw,Math.atan2(tx-c.x,zt-c.z));let steer=-clamp(err*2.6,-1,1);
 let vd=a.speed*(1-.22*S.W.rain)*(1-.45*S.W.fog)*(1-.3*S.W.sand);let blocked=null,gapMin=1e9;
 const others=[];const pc=curCar();if(pc&&S.player.inCar>=0)others.push(pc);for(const o of S.cars)if(Math.hypot(o.x-c.x,o.z-c.z)<80)others.push(o);for(const o of S.traffic)if(o!==c&&Math.hypot(o.x-c.x,o.z-c.z)<80)others.push(o);
 for(const o of others){const dx=o.x-c.x,dz=o.z-c.z;const f=dx*fx+dz*fz,l=Math.abs(dx*lx+dz*lz);const sz=(carModel(o).dims.W+carModel(c).dims.W)/2+.5;
  if(f>0&&f<55&&l<sz+.7&&f<gapMin){gapMin=f;blocked=o;}}
 if(blocked){const os=blocked.vx*fx+blocked.vz*fz;const oncoming=os<-2;
  if(!oncoming&&!a.over&&os<a.speed-3&&gapMin<42&&clearOpp(c,lane)){a.over=true;a.overT=7;}
  if(a.over&&gapMin<7&&oncoming===false){vd=Math.min(vd,os);}
  else if(!a.over||oncoming){vd=Math.min(vd,Math.max(0,os-(gapMin<14?5:0)));if(gapMin<10)vd=0;}}
 if(a.over){a.overT-=dt;if(!blocked||a.overT<=0){if(a.overT<=-1||!blocked)a.over=false;}}
 const vF=c.speed;const e=vd-vF;return{throttle:e>0?clamp(e*.45,0,1):0,brake:e<0?clamp(-e*.35,0,1):0,steer,hand:false};}
function clearOpp(c,lane){const dir=lane;for(const o of [curCar(),...S.traffic]){if(!o||o===c)continue;const f=(-(o.z-c.z))*dir;const lat=(o.x-roadX(o.z))*lane;if(lat<0&&f>-25&&f<190)return false;}return true;}
function updateNpcs(dt){const p=S.player;nearTilesWide(p.x,p.z,t=>{for(const n of t.npcs){const d=Math.hypot(n.x-p.x,n.z-p.z);if(d>140)continue;
  if(n.kind==='vendor'){if(d<8){const ty=Math.atan2(p.x-n.x,p.z-n.z);n.yaw+=angDiff(n.yaw,ty)*Math.min(1,dt*3);}continue;}
  n.t=(n.t||0)-dt;if(n.t<=0||(n.tx===undefined)){n.tx=n.home[0]+(Math.random()-.5)*14;n.tz=n.home[1]+(Math.random()-.5)*10;n.t=3+Math.random()*6;n.pause=Math.random()<.35?2:0;}
  const dx=n.tx-n.x,dz=n.tz-n.z,dd=Math.hypot(dx,dz);if(n.pause>0){n.pause-=dt;n.moving=false;continue;}
  if(dd>.6){const sp=1.25;const nx=n.x+dx/dd*sp*dt,nz=n.z+dz/dd*sp*dt;const r=pushCircle(nx,nz,.35,n.y||0,_pc);n.x=r.x;n.z=r.z;n.yaw+=angDiff(n.yaw,Math.atan2(dx,dz))*Math.min(1,dt*8);n.phase+=dt*6;n.moving=true;n.y=groundAt(n.x,n.z);}else n.moving=false;}});}
function nearTilesWide(x,z,fn){const cx=Math.floor(x/TILE),cz=Math.floor(z/TILE);for(let a=-1;a<=1;a++)for(let b=-1;b<=1;b++){const t=WLD.tiles.get(tkey(cx+a,cz+b));if(t)fn(t);}}
/* ================= الحفظ والتحميل ================= */
const SAVE_KEY='milezero_save_v1';let _memSave=null;
function serializeCar(c){return{id:c.id,type:c.type,paint:c.paint,variant:c.variant,x:c.x,z:c.z,yaw:c.yaw,battery:c.battery,batCharge:c.batCharge,fuel:c.fuel,engineHP:c.engineHP,tires:c.tires,bodyHP:c.bodyHP,owned:c.owned,price:c.price,sale:c.sale,storage:c.storage,lights:c.lights,eng:c.eng,turboKit:c.turboKit,clutchHP:c.clutchHP,shockHP:c.shockHP};}
function savePersist(){try{const car=curCar();const data={v:1,money:S.money,inv:S.inv,partQ:S.partQ,hour:S.hour,day:S.day,fatigue:S.fatigue,hunger:S.hunger,thirst:S.thirst,dist:S.dist,taken:S.taken,spawned:S.spawned,
  player:{x:S.player.x,z:S.player.z,yaw:S.player.yaw,inCar:S.player.inCar},cur:S.cur,cars:S.cars.map(serializeCar),W:{kind:S.W.kind,cloud:S.W.tc,rain:S.W.tr,fog:S.W.tf,sand:S.W.ts},carSeq:S.carSeq,obj:S.objective,mile:S.mile||0};
  _memSave=JSON.stringify(data);try{localStorage.setItem(SAVE_KEY,_memSave);}catch(e){}}catch(e){}}
function loadSave(){let raw=null;try{raw=localStorage.getItem(SAVE_KEY);}catch(e){}if(!raw)raw=_memSave;if(!raw)return null;try{const d=JSON.parse(raw);return d&&d.v===1?d:null;}catch(e){return null;}}
function applySave(d){S.money=d.money;S.inv=d.inv||{};S.partQ=d.partQ||{};S.hour=d.hour;S.day=d.day;S.fatigue=d.fatigue;S.hunger=d.hunger;S.thirst=d.thirst;S.dist=d.dist||0;S.taken=d.taken||{};S.spawned=d.spawned||{};S.carSeq=d.carSeq||1;S.objective=d.obj||0;S.mile=d.mile||0;
 S.cars=d.cars.map(o=>{const c=makeCar(Object.assign({},o,{cond:.7}));Object.assign(c,{battery:o.battery,batCharge:o.batCharge,fuel:o.fuel,engineHP:o.engineHP,tires:o.tires,bodyHP:o.bodyHP,owned:o.owned,price:o.price,sale:o.sale,storage:o.storage||{},lights:o.lights,eng:o.eng||'stock',turboKit:+o.turboKit||0,clutchHP:o.clutchHP===undefined?.8:o.clutchHP,shockHP:o.shockHP===undefined?.8:o.shockHP,y:groundAt(o.x,o.z)});return c;});
 S.cur=d.cur;S.player.x=d.player.x;S.player.z=d.player.z;S.player.yaw=d.player.yaw;S.player.inCar=d.player.inCar;S.player.y=groundAt(S.player.x,S.player.z);
 if(S.player.inCar>=0&&!S.cars[S.player.inCar]){S.player.inCar=-1;S.cur=-1;}
 if(d.W){S.W.kind=d.W.kind;S.W.tc=d.W.cloud;S.W.tr=d.W.rain;S.W.tf=d.W.fog;S.W.ts=d.W.sand;}}
function onTileBuilt(T){
 for(const it of T.inter){if(it.kind!=='spawn-car'||S.spawned[it.id])continue;S.spawned[it.id]=1;const c=makeCar(it);
  if(it.variant==='wreck'&&!it.rare){c.battery=Math.random()<.1;c.batCharge=c.battery?.25:0;c.fuel=Math.random()*1.2;for(let k=0;k<4;k++)if(Math.random()<.45)c.tires[k]=0;if(Math.random()<.4)c.engineHP=Math.min(c.engineHP,.18);c.engineOn=false;}
  S.cars.push(c);}}

/* ================= المرحلة 5أ: رسم المشهد ================= */
let FARRING=null;const ITEM_MESH={};
function itemMesh(k){if(ITEM_MESH[k])return ITEM_MESH[k];const mb=new MB();
 if(k==='jerrycan'){mb.box(0,.22,0,.34,.44,.16,'#c0392b',MAT.paint);mb.box(0,.47,0,.14,.06,.1,'#222',MAT.flat);mb.box(.1,.46,0,.04,.08,.04,'#e8d200',MAT.flat);}
 else if(k==='battery'){mb.box(0,.15,0,.28,.3,.18,'#1d2a38',MAT.flat);mb.box(-.07,.32,0,.05,.04,.05,'#c0392b',MAT.flat);mb.box(.07,.32,0,.05,.04,.05,'#222',MAT.flat);}
 else if(k==='tire'){mb.cyl('y',0,.15,0,.33,.26,14,'#161618',MAT.rubber,'#222');mb.cyl('y',0,.15,0,.17,.28,10,'#9ea2a8',MAT.chrome,'#9ea2a8');}
 else if(k==='parts'){mb.box(0,.12,0,.34,.22,.24,'#7f8c8d',MAT.metal);mb.cyl('z',0,.17,.13,.09,.03,8,'#bdc3c7',MAT.chrome,false);}
 else if(k==='tools'){mb.box(0,.12,0,.42,.24,.2,'#e67e22',MAT.paint);mb.box(0,.26,0,.28,.03,.04,'#333',MAT.flat);}
 else if(k==='food'){mb.box(0,.1,0,.3,.2,.22,'#d9a441',MAT.flat);mb.box(0,.21,0,.22,.04,.16,'#c0392b',MAT.flat);}
 else if(k==='water'){mb.cyl('y',0,.2,0,.07,.4,8,'#4aa3e0',[.5,0,0],'#fff');mb.cyl('y',.12,.2,0,.07,.4,8,'#4aa3e0',[.5,0,0],'#fff');}
 else if(k.startsWith('eng_')){mb.box(0,.3,0,.7,.45,.5,'#5a6672',MAT.metal);mb.box(0,.58,0,.5,.12,.35,'#2a2f35',MAT.flat);for(let i=0;i<4;i++)mb.cyl('y',-.24+i*.16,.68,0,.05,.12,6,'#9aa3ab',MAT.chrome,false);mb.box(.42,.3,0,.12,.3,.4,'#a85a2a',MAT.rust);}
 else{mb.box(0,.04,0,.26,.04,.14,'#27ae60',MAT.flat);mb.box(0,.09,0,.26,.04,.14,'#2ecc71',MAT.flat);mb.box(0,.14,0,.26,.04,.14,'#27ae60',MAT.flat);}
 return ITEM_MESH[k]=mb.finish(R.gl);}
const SHAD=new Float32Array(7*3*14*60);
function addShadow(x,y,z,yaw,hl,hw,alpha,o){const N=12,c=Math.cos(yaw),s=Math.sin(yaw);
 const P=(a,k)=>{const lx=Math.cos(a)*hw*k,lz=Math.sin(a)*hl*k;return[x+lx*c+lz*s,y,z-lx*s+lz*c];};
 for(let i=0;i<N;i++){const a0=i/N*TAU,a1=(i+1)/N*TAU;const p0=P(a0,1),p1=P(a1,1);
  for(const[pp,al]of[[[x,y,z],alpha],[p0,0],[p1,0]]){const yy=groundAt(pp[0],pp[2])+.07;SHAD.set([pp[0]-R.org[0],yy,pp[2]-R.org[1],0,0,0,al],o);o+=7;}}
 return o;}
const _SM=M4.id();
let _lastEnv=null;
function carDrawState(c,i,isPlayer){const v=c.vis||{pitch:0,roll:0,y:c.y};const t=c.tires;
 return{x:c.x,y:v.y,z:c.z,yaw:c.yaw,pitch:v.pitch,roll:v.roll,steer:(c.steerVis!==undefined?c.steerVis:(c.steer||0)),spin:c.spin,spinR:c.spinR,susp:c.susp,hood:c.hood,door:c.door,trunk:c.trunk,cdoor:!!c.doorOpen,battery:c.battery,flat:[t[1]<=.02,t[0]<=.02,t[3]<=.02,t[2]<=.02],
  int:isPlayer||c.door>.05||c.hood>.05};}
function renderScene(E,cam,opt){
 opt=opt||{};const car=curCar(),inCar=S.player.inCar>=0&&car;
 // سطوع داخلي في المقصورة ليلاً
 if(inCar&&S.cam.mode==='cockpit'){E=Object.assign({},E);E.ambT=E.ambT.map(v=>v+.05);E.ambG=E.ambG.map(v=>v+.03);}
 // المصباح الأمامي للسيارة
 E.spotOn=0;const flashing=!!(car&&S.player.inCar>=0&&!S.menu&&IN.b[B.P1]&&car.battery&&car.batCharge>0);if(car&&(car.lights||flashing)&&(car.battery&&car.batCharge>0)){const m=carModel(car),d=m.dims;const p=cw(car,0,d.zF-.3);E.spotPos=[p[0],(car.vis?car.vis.y:car.y)+d.headY+.1,p[1]];
  const f=Math.sin(car.yaw),g=Math.cos(car.yaw);E.spotDir=[f*.985,flashing?-.03:-.12,g*.985];E.spotOn=flashing?2.8:(isNight()||S.W.fog>.3||S.W.rain>.6?1:.45);}
 R.begin(cam,E);frustumUpdate(R.vpAbs);const gl=R.gl;
 gl.disable(gl.CULL_FACE);M4.trans(_T1,cam.x,0,cam.z);R.draw(FARRING,_T1);gl.enable(gl.CULL_FACE);
 const tiles=drawWorld();
 // أغراض
 const t=S.t;
 for(const T of WLD.tiles.values()){if(Math.abs(T.x0+50-cam.x)>130||Math.abs(T.z0+50-cam.z)>130)continue;
  for(const m of T.items){if(S.taken[m.id])continue;const d=Math.hypot(m.x-cam.x,m.z-cam.z);if(d>70)continue;const gy=(m.y!==undefined?m.y:groundAt(m.x,m.z));
   M4.trs(_SM,m.x,gy+.05+Math.sin(t*2+m.x)*.04,m.z,t*.8+m.z,0,0,m.item==='tire'?1:1.15);R.draw(itemMesh(m.item),_SM);}}
 // سيارات
 let o=0;const draw=(c,i,isP)=>{const d=Math.hypot(c.x-cam.x,c.z-cam.z);if(d>380)return;const m=carModel(c);if(!inFrustum(c.x,c.y+1.2,c.z,m.dims.L*.8))return;if(!tileAt(c.x,c.z))return;
  drawCar(m,carDrawState(c,i,isP||d<18));if(o<SHAD.length-7*40&&d<120)o=addShadow(c.x+0,c.y,c.z,c.yaw,m.dims.L*.52,m.dims.W*.56,.5,o);};
 for(let i=0;i<S.cars.length;i++)draw(S.cars[i],i,inCar&&i===S.cur&&S.cam.mode==='cockpit');
 for(const c of S.traffic)draw(c,-1,false);drawAnimals();
 // شخصيات
 for(const T of WLD.tiles.values()){if(Math.abs(T.x0+50-cam.x)>130||Math.abs(T.z0+50-cam.z)>130)continue;for(const n of T.npcs){const d=Math.hypot(n.x-cam.x,n.z-cam.z);if(d>110)continue;
  const wk=getWalker(n.shirt,n.pants,n.skin,n.hair);drawWalker(wk,n.x,n.y!==undefined?n.y:groundAt(n.x,n.z),n.z,n.yaw||0,n.phase||0,n.moving?.55:0);if(o<SHAD.length-7*40)o=addShadow(n.x,n.y||groundAt(n.x,n.z),n.z,0,.35,.35,.4,o);}}
 const p=S.player;if(false){const wk=getWalker('#3a6fb0','#2d3748','#e0b48c','#2a2018');const sp=p.speed;drawWalker(wk,p.x,p.y,p.z,p.yaw,p.phase,Math.min(.7,sp*.18),0);o=addShadow(p.x,p.y,p.z,0,.38,.38,.45,o);}
 R.setPass(1);for(let i=0;i<S.cars.length;i++){const c=S.cars[i];if(Math.hypot(c.x-cam.x,c.z-cam.z)<90&&tileAt(c.x,c.z))drawCar(carModel(c),carDrawState(c,i,Math.hypot(c.x-cam.x,c.z-cam.z)<18||(inCar&&i===S.cur)));}
 for(const c of S.traffic){if(Math.hypot(c.x-cam.x,c.z-cam.z)<90&&inFrustum(c.x,c.y+1.2,c.z,5))drawCar(carModel(c),carDrawState(c,-1,false));}
 for(const t of WLD.tiles.values())if(t.hasPane&&Math.abs(t.x0+50-cam.x)<130&&Math.abs(t.z0+50-cam.z)<130&&inFrustum((t.x0+t.x1)/2,(t.ymin+t.ymax)/2,(t.z0+t.z1)/2,Math.hypot(TILE/2,TILE/2,(t.ymax-t.ymin)/2)))R.draw(t.mesh);R.setPass(0);
 if(o)R.drawBasic(SHAD,o/7,gl.TRIANGLES);
 // جسيمات: سحب
 if(PT.n)R.drawPoints(PT.a,PT.n,PT.base);
 if(S.W.rain>.04)drawRain(0,cam.y,0,E);
 if(S.W.sand>.1){const n=Math.floor(160*S.W.sand);const a=new Float32Array(8*n);for(let i=0;i<n;i++){const h1=hash2(i,1,3)/4294967296,h2=hash2(i,2,3)/4294967296,h3=hash2(i,3,3)/4294967296;
   const x=(h1-.5)*50+((t*9*(.6+h3))%50)-25,z=(h2-.5)*50,y=cam.y-2+h3*8;a.set([x,y,z,.5,.8,.65,.4,.35],i*8);}R.drawPoints(a,n);}
 return tiles;}
// الجسيمات الخاصة بالسيارات
function carEffects(c,dt,isPlayer){const m=carModel(c),d=m.dims;const sp=Math.abs(c.speed);
 if(c.engineOn&&Math.random()<dt*(3+sp*.3)){const p=cw(c,.4,d.zRr-.1);emit(p[0],c.y+.28,p[1],-Math.sin(c.yaw)*1.2+(Math.random()-.5)*.3,.5,-Math.cos(c.yaw)*1.2,.9,.3,.7,.7,.72,.18,2.5);}
 if(c.engineHP<.35&&c.engineOn&&Math.random()<dt*10){const p=cw(c,0,d.zF-.6);emit(p[0],c.y+1.1,p[1],(Math.random()-.5)*.5,1.4,(Math.random()-.5)*.5,1.6,.5,.25,.25,.25,.5,3);}
 if(sp>5&&Math.abs(c.x-roadX(c.z))>roadHW(c.z)+SHOULDER&&Math.random()<dt*sp*.9){const w=Math.random()<.5?[d.hw,d.rearZ]:[-d.hw,d.rearZ];const p=cw(c,w[0],w[1]);const b=biomeAt(-c.z);const col=[[.55,.5,.38],[.82,.7,.45],[.45,.45,.35],[.55,.52,.48]][b];emit(p[0],c.y+.15,p[1],(Math.random()-.5)*1.2,.9,(Math.random()-.5)*1.2,1.2,.6,col[0],col[1],col[2],.38,3);}
 if(c.slip>3.5&&sp>6&&Math.random()<dt*30){const w=Math.random()<.5?[d.hw,d.rearZ]:[-d.hw,d.rearZ];const p=cw(c,w[0],w[1]);emit(p[0],c.y+.1,p[1],(Math.random()-.5)*.6,.5,(Math.random()-.5)*.6,.9,.5,.85,.85,.85,.3,3);}}

/* ================= المرحلة 5ب: الواجهة، قائمة الانتظار، الصوت، الحلقة الرئيسية ================= */
const FONTS=[['كوفي مربعي',"'Reem Kufi','Noto Kufi Arabic','Cairo',Tahoma,Arial,sans-serif"],['طبيعي (تجوال)',"'Tajawal','Noto Sans Arabic','Cairo',Tahoma,Arial,sans-serif"],['كلاسيكي (أميري)',"'Amiri','Noto Naskh Arabic','Traditional Arabic','Scheherazade New',serif"]];
let FONT_I=0;try{FONT_I=Math.max(0,Math.min(FONTS.length-1,+localStorage.getItem('mz_font')||0));}catch(e){}
let FONT=FONTS[FONT_I][1];
try{if(document.fonts&&document.fonts.load)for(const f of['400 20px "Reem Kufi"','600 20px "Reem Kufi"','700 20px "Reem Kufi"','500 20px Tajawal','700 20px Tajawal','800 20px Tajawal'])document.fonts.load(f).catch(()=>{});}catch(e){}
const cvMain=document.getElementById('c'),ctx=cvMain.getContext('2d');
function txt(s,x,y,size,color,align,weight){ctx.font=(weight||'600')+' '+size+'px '+FONT;ctx.fillStyle=color||'#fff';ctx.textAlign=align||'right';ctx.textBaseline='middle';ctx.direction='rtl';ctx.fillText(s,x,y);}
function rrect(x,y,w,h,r,fill,stroke){ctx.beginPath();ctx.moveTo(x+r,y);ctx.arcTo(x+w,y,x+w,y+h,r);ctx.arcTo(x+w,y+h,x,y+h,r);ctx.arcTo(x,y+h,x,y,r);ctx.arcTo(x,y,x+w,y,r);ctx.closePath();if(fill){ctx.fillStyle=fill;ctx.fill();}if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=2;ctx.stroke();}}
const BTN_COL={P1:'#4f86f7',P2:'#e0565b',P3:'#d779c8',P4:'#41c08a',A1:'#9aa3ad',B1:'#9aa3ad',A2:'#9aa3ad',B2:'#9aa3ad',M1:'#c9a94a',S1:'#9aa3ad',S2:'#9aa3ad'};
function chip(btn,x,y){const w=btn.length>2?52:46;rrect(x-w/2,y-17,w,34,17,BTN_COL[btn]||'#888');ctx.font='800 17px Arial,sans-serif';ctx.fillStyle='#fff';ctx.textAlign='center';ctx.textBaseline='middle';ctx.direction='ltr';ctx.fillText(btn,x,y+1);}
function bar(x,y,w,h,v,c,bg){rrect(x,y,w,h,h/2,bg||'rgba(255,255,255,.14)');if(v>0.005){ctx.save();ctx.beginPath();ctx.rect(x,y,w*clamp(v,0,1),h);ctx.clip();rrect(x,y,w,h,h/2,c);ctx.restore();}}
const CLRS={good:'#5fd08b',mid:'#e3b341',bad:'#e5584f'};const cond=v=>v>.55?CLRS.good:v>.25?CLRS.mid:CLRS.bad;
/* ================= الصوت (WebAudio، بالكود فقط) ================= */
const AU={ctx:null,on:true,ready:false};
function audioInit(){if(AU.ctx||!AU.on)return;try{const AC=window.AudioContext||window.webkitAudioContext;if(!AC)return;const a=AU.ctx=new AC();
 AU.master=a.createGain();AU.master.gain.value=.7;AU.master.connect(a.destination);
 const nb=a.createBuffer(1,a.sampleRate*2,a.sampleRate),d=nb.getChannelData(0);for(let i=0;i<d.length;i++)d[i]=Math.random()*2-1;AU.nb=nb;
 const noise=(type,f,q)=>{const s=a.createBufferSource();s.buffer=nb;s.loop=true;const fl=a.createBiquadFilter();fl.type=type;fl.frequency.value=f;fl.Q.value=q||.7;const g=a.createGain();g.gain.value=0;s.connect(fl);fl.connect(g);g.connect(AU.master);s.start();return{s,fl,g};};
 AU.wind=noise('bandpass',500,.5);AU.rain=noise('highpass',2500,.4);AU.skid=noise('bandpass',1700,3);AU.amb=noise('lowpass',180,.5);AU.road=noise('lowpass',420,.6);
 const mkw=h=>{const re=new Float32Array(h.length+1),im=new Float32Array(h.length+1);for(let i=0;i<h.length;i++)im[i+1]=h[i];return a.createPeriodicWave(re,im);};
 AU.waves={v4:mkw([1,.7,.5,.35,.25,.18,.12,.08]),v6:mkw([1,.8,.55,.42,.3,.2,.14,.1]),v8:mkw([1,.55,.9,.4,.55,.25,.3,.15,.2]),sport:mkw([.8,1,.7,.9,.55,.6,.35,.3,.2,.15]),diesel:mkw([1,.3,.8,.2,.6,.15,.4]),small:mkw([1,.4,.25,.12,.08])};
 const mkEng0=()=>{const o1=a.createOscillator(),o2=a.createOscillator(),lp=a.createBiquadFilter(),g=a.createGain();o1.type='sawtooth';o2.type='square';lp.type='lowpass';lp.frequency.value=500;g.gain.value=0;
  const g2=a.createGain();g2.gain.value=.45;o1.connect(lp);o2.connect(g2);g2.connect(lp);lp.connect(g);g.connect(AU.master);o1.start();o2.start();return{o1,o2,lp,g};};
 const mkEng=()=>{const o1=a.createOscillator(),o2=a.createOscillator(),o3=a.createOscillator(),lp=a.createBiquadFilter(),g=a.createGain(),ws=a.createWaveShaper();
  o1.setPeriodicWave(AU.waves.v4);o2.type='sine';o3.type='triangle';lp.type='lowpass';lp.frequency.value=500;lp.Q.value=2.2;g.gain.value=0;
  const cv=new Float32Array(257);for(let i=0;i<257;i++){const x=i/128-1;cv[i]=Math.tanh(x*2.6)*.9;}ws.curve=cv;
  const g2=a.createGain();g2.gain.value=.55;const g3=a.createGain();g3.gain.value=.22;o1.connect(ws);o2.connect(g2);g2.connect(ws);o3.connect(g3);g3.connect(ws);ws.connect(lp);lp.connect(g);g.connect(AU.master);
  const ns=a.createBufferSource();ns.buffer=nb;ns.loop=true;const nf=a.createBiquadFilter();nf.type='bandpass';nf.frequency.value=900;nf.Q.value=.8;const ng=a.createGain();ng.gain.value=0;ns.connect(nf);nf.connect(ng);ng.connect(AU.master);
  const tb=a.createOscillator(),tg=a.createGain();tb.type='sine';tb.frequency.value=3000;tg.gain.value=0;tb.connect(tg);tg.connect(AU.master);
  const lf=a.createOscillator(),lfg=a.createGain();lf.type='sine';lf.frequency.value=9;lfg.gain.value=0;lf.connect(lfg);lfg.connect(g.gain);lf.start();
  o1.start();o2.start();o3.start();ns.start();tb.start();return{o1,o2,o3,lp,g,ng,nf,tg,tb,lf,lfg,type:null};};
 AU.eng=mkEng();AU.eng2=mkEng();
 const h1=a.createOscillator(),h2=a.createOscillator(),hg=a.createGain();h1.type='square';h2.type='square';h1.frequency.value=415;h2.frequency.value=520;hg.gain.value=0;h1.connect(hg);h2.connect(hg);hg.connect(AU.master);h1.start();h2.start();AU.horn=hg;
 AU.ready=true;}catch(e){AU.ready=false;}}
function sfxNoise(dur,f,vol,type){if(!AU.ready)return;const a=AU.ctx,s=a.createBufferSource();s.buffer=AU.nb;const fl=a.createBiquadFilter();fl.type=type||'lowpass';fl.frequency.value=f;const g=a.createGain();g.gain.setValueAtTime(vol,a.currentTime);g.gain.exponentialRampToValueAtTime(.001,a.currentTime+dur);s.connect(fl);fl.connect(g);g.connect(AU.master);s.start();s.stop(a.currentTime+dur+.05);}
function sfxTone(f,dur,vol,type){if(!AU.ready)return;const a=AU.ctx,o=a.createOscillator(),g=a.createGain();o.type=type||'sine';o.frequency.value=f;g.gain.setValueAtTime(vol,a.currentTime);g.gain.exponentialRampToValueAtTime(.001,a.currentTime+dur);o.connect(g);g.connect(AU.master);o.start();o.stop(a.currentTime+dur+.05);}
function setEng(E,c,thr,vol,pan){const T=ENG[c.st.eng]||ENG.v4;o1(E,T,c,thr,vol);}
function o1(E,T,c,thr,vol){const sp=Math.abs(c.speed),mx=c.st.max,gearW=mx/5,g=Math.min(4,Math.floor(sp/gearW)),rn=clamp((sp-g*gearW)/gearW,0,1),on=c.engineOn?1:0;
 // هبوط الدورات عند تغيير الغيار
 if(E.gear!==undefined&&E.gear!==g&&g>E.gear)E.dip=1;E.gear=g;E.dip=Math.max(0,(E.dip||0)-.06);
 let rpm=(c.starting?.25:0)+(on?(.16+.84*(g===0?Math.min(1,.25+rn*.9+thr*.3):(.3+.7*rn))):0);rpm=Math.max(0,rpm-E.dip*.3);
 E.rpm=(E.rpm===undefined?rpm:E.rpm+(rpm-E.rpm)*.22);const R=E.rpm;
 const f=T.f0*(1+R*(T.f1/T.f0-1)*.9),a=AU.ctx.currentTime;
 E.o1.type=T.w;E.o1.frequency.setTargetAtTime(f,a,.035);E.o2.frequency.setTargetAtTime(f*.5,a,.035);E.o3.frequency.setTargetAtTime(f*2.013,a,.035);
 E.lp.frequency.setTargetAtTime(320+R*1500+thr*900,a,.05);
 const base=(on||c.starting)?vol*(.06+thr*.07+R*.04):0;
 E.g.gain.setTargetAtTime(base,a,.06);
 // نبض الاحتراق (واضح عند الدوران البطيء)
 E.lf.frequency.setTargetAtTime(5+R*26,a,.05);E.lfg.gain.setTargetAtTime(base*.4*(1-R*.75),a,.05);
 // ضجيج السحب والميكانيك
 E.nf.frequency.setTargetAtTime(500+R*1700,a,.06);E.ng.gain.setTargetAtTime(on?vol*(.003+thr*R*.028):0,a,.06);
 // فرقعة عند رفع القدم من البنزين بسرعة عالية
 if((E.lt||0)>.6&&thr<.15&&R>.55&&on&&!E.pop){E.pop=1;sfxNoise(.14,420,vol*.07,'bandpass');setTimeout(()=>{if(AU.ready)sfxNoise(.08,700,vol*.04,'bandpass');},120);}
 if(thr>.3)E.pop=0;E.lt=thr;}
let _lastStep=0,_lastHorn=0;
function updateAudio(dt){if(!AU.ready)return;const a=AU.ctx.currentTime;const car=curCar(),inCar=S.player.inCar>=0&&car;
 if(S.paused||S.screen!=='play'){AU.master.gain.setTargetAtTime(S.screen==='play'?0:.0,a,.1);return;}AU.master.gain.setTargetAtTime(.7,a,.1);
 if(car){const thr=inCar?IN.v[B.B2]:0;o1(AU.eng,ENG[car.st.eng]||ENG.v4,car,thr,inCar?1:.5);
  const sp=Math.abs(car.speed);AU.wind.g.gain.setTargetAtTime(inCar?clamp(sp/45,0,1)*.2*(S.cam.mode==='cockpit'?.7:1):0,a,.1);AU.wind.fl.frequency.setTargetAtTime(300+sp*18,a,.1);
  AU.road.g.gain.setTargetAtTime(inCar?clamp(sp/30,0,1)*.07*(Math.abs(car.x-roadX(car.z))>roadHW(car.z)+SHOULDER?2:1):0,a,.1);
  AU.skid.g.gain.setTargetAtTime(inCar&&car.slip>3.5&&sp>6?clamp((car.slip-3)/8,0,1)*.22:0,a,.05);
 }else{AU.eng.g.gain.setTargetAtTime(0,a,.1);AU.wind.g.gain.setTargetAtTime(0,a,.1);AU.skid.g.gain.setTargetAtTime(0,a,.1);}
 // أقرب سيارة مرور
 let nb=null,nd=90;for(const c of S.traffic){const d=Math.hypot(c.x-S.cam.x,c.z-S.cam.z);if(d<nd){nd=d;nb=c;}}
 if(nb){o1(AU.eng2,ENG[nb.st.eng]||ENG.v4,nb,(nb._p2?(SPL.thr||0):.5),clamp(1-nd/90,0,1)*1.1);}else AU.eng2.g.gain.setTargetAtTime(0,a,.2);
 AU.rain.g.gain.setTargetAtTime(S.W.rain*.12*(inCar&&S.cam.mode==='cockpit'?.6:1),a,.3);
 AU.amb.g.gain.setTargetAtTime(S.W.sand*.2,a,.4);
 AU.horn.gain.setTargetAtTime(inCar&&IN.b[B.S1]&&!S.menu?.14:0,a,.02);
 if(S.fx.crash>0){sfxNoise(.5,900,.5*S.fx.crash);sfxTone(70,.35,.4*S.fx.crash,'sine');S.fx.crash=0;}
 if(S.fx.start){sfxNoise(.9,300,.25,'bandpass');sfxTone(55,.8,.18,'square');S.fx.start=0;}
 if(S.fx.fill){S.fx.fill=0;if(S.t-(_lastStep)>.12){_lastStep=S.t;sfxNoise(.12,2200,.05,'bandpass');}}
 if(!inCar&&S.player.speed>.5){const ph=Math.floor(S.player.phase/PI);if(ph!==_lastStep){_lastStep=ph;sfxNoise(.06,700+Math.random()*300,.07);}}}
/* ================= الإضاءة والـ HUD ================= */
let ENVC={};
function drawMinimap(){const px=S.cam.x,pz=S.cam.z;const car=curCar(),inCar=S.player.inCar>=0&&car;const x0=S.player.x,z0=S.player.z;const h=inCar?car.yaw:S.cam.yaw;
 const cx=1176,cy=148,r=78,k=.13;const fx=Math.sin(h),fz=Math.cos(h),rx=-Math.cos(h),rz=Math.sin(h);
 const P=(x,z)=>{const dx=x-x0,dz=z-z0;return[cx+(dx*rx+dz*rz)*k,cy-(dx*fx+dz*fz)*k];};
 ctx.save();ctx.beginPath();ctx.arc(cx,cy,r,0,TAU);ctx.fillStyle='rgba(10,16,24,.62)';ctx.fill();ctx.clip();
 ctx.strokeStyle='#8d949c';ctx.lineWidth=5;ctx.lineJoin='round';ctx.beginPath();let first=true;for(let zz=z0-640;zz<=z0+640;zz+=24){if(zz>150)continue;const p=P(roadX(zz),zz);if(first){ctx.moveTo(p[0],p[1]);first=false;}else ctx.lineTo(p[0],p[1]);}ctx.stroke();
 ctx.strokeStyle='#d8d3a0';ctx.lineWidth=1;ctx.setLineDash([4,5]);ctx.stroke();ctx.setLineDash([]);
 const s=-z0;for(let kk=Math.max(0,Math.floor((s-700)/BLK));kk<=Math.floor((s+900)/BLK);kk++){const b=blockInfo(kk);if(b.kind==='none')continue;if(!{gas:1,city:1,village:1,dealer:1,ruins:1}[b.kind])continue;const z=-b.sc,p=P(roadX(z)+b.side*30,z);
  const col={gas:'#f2a33a',city:'#9db3c9',village:'#8fc28a',dealer:'#e86f6f',ruins:'#b49be0'}[b.kind];ctx.fillStyle=col;ctx.beginPath();if(b.kind==='city')ctx.rect(p[0]-5,p[1]-5,10,10);else ctx.arc(p[0],p[1],5,0,TAU);ctx.fill();
  if(b.kind==='gas'){ctx.fillStyle='#222';ctx.font='700 8px Arial';ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText('G',p[0],p[1]+.5);}if(b.kind==='dealer'){ctx.fillStyle='#fff';ctx.font='700 9px Arial';ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText('م',p[0],p[1]+.5);}}
 const g=P(GARAGE.cx,GARAGE.cz);ctx.fillStyle='#e6e6e6';ctx.fillRect(g[0]-4,g[1]-4,8,8);
 ctx.restore();ctx.beginPath();ctx.arc(cx,cy,r,0,TAU);ctx.strokeStyle='rgba(255,255,255,.55)';ctx.lineWidth=2;ctx.stroke();
 ctx.fillStyle='#4f86f7';ctx.beginPath();ctx.moveTo(cx,cy-9);ctx.lineTo(cx+6,cy+7);ctx.lineTo(cx,cy+3);ctx.lineTo(cx-6,cy+7);ctx.closePath();ctx.fill();ctx.strokeStyle='#fff';ctx.lineWidth=1.5;ctx.stroke();
 txt('الخريطة',cx+r,cy-r-10,13,'#cfd6de','right','600');}
const OBJ=['اذهب إلى طاولة العمل في الكراج والتقط البطارية (P1)','اقترب من مقدمة السيارة الفضية واضغط P3 لتركيب البطارية، وخذ جالون الوقود أيضاً','اركب السيارة (P1) ثم شغّل المحرك (A2)','قُد السيارة إلى الطريق: B2 للتسارع، B1 للفرامل، P1 تكبيس الأنوار، العصا اليسرى للتوجيه','سافر شمالاً… محطة الوقود الأولى بعد ٤٠٠ متر. اضغط S2 لمنظور السائق','الرحلة الكبرى إلى «قمة الجبل» — أول ٥٠ كم صحراء. محطة كل ١٠٠ كم'];
const DEST_M=100000000,MILE_M=100000;
function updateObjective(){const A=S.cars.find(c=>c.id==='g:A');let o=S.objective;
 if(o===0&&(S.inv.battery>0||(A&&A.battery)))o=1;if(o===1&&A&&A.battery)o=2;if(o===2&&S.player.inCar>=0&&curCar()&&curCar().engineOn)o=3;if(o===3&&S.player.z<-60)o=4;if(o===4&&S.dist>900)o=5;if(o>S.objective){S.objective=o;}
 if(S.objective===5){const m=Math.floor(Math.max(S.dist,-S.player.z)/MILE_M);if(m>(S.mile||0)){S.mile=m;if(m*MILE_M>=DEST_M){S.objective=6;S.money+=5000;S.ending=1;S.endDay=S.day;savePersist();}else{S.money+=1200;toast('📍 محطة '+AR(m*100)+' كم — +١٢٠٠ ريال. المتبقي '+AR(Math.round((DEST_M-m*MILE_M)/1000))+' كم',4);}}}}
function drawCluster(car){const m=carModel(car);if(!m.sw||!R.proj||!R.vpAbs)return;const sc=m.scale||1,sn=Math.sin(car.yaw),cs=Math.cos(car.yaw),v=R.vpAbs;
 const P=(lx,ly,lz)=>{lx*=sc;ly*=sc;lz*=sc;const x=car.x+lx*cs+lz*sn,y=(car.vis?car.vis.y:car.y)+ly,z=car.z-lx*sn+lz*cs,w=v[3]*x+v[7]*y+v[11]*z+v[15];if(w<=.05)return null;return[(((v[0]*x+v[4]*y+v[8]*z+v[12])/w*.5+.5)*HV.w-HV.ox)/HV.sc,((1-((v[1]*x+v[5]*y+v[9]*z+v[13])/w*.5+.5))*HV.h-HV.oy)/HV.sc,R.proj[5]*(HV.h/2)/w/HV.sc];};
 const sp=m.sw.pos,gy=(sp[1]||0)+(m.clusterDY===undefined?.06:m.clusterDY),gz=sp[2]+.03,on=car.engineOn,spd=Math.abs(car.speed),mx=car._maxv||car.st.max,kmh=spd*3.6;
 const gW=mx/5,g=Math.max(1,1+Math.min(4,Math.floor(spd/gW))),fr=Math.min(1,(spd-(g-1)*gW)/gW),thr=(IN.v&&IN.v[B.B2])||0;
 const rpmT=on?(spd<.6?.14+.55*thr:.24+.56*fr+.12*thr):0;car._sn=(car._sn||0)+(kmh-(car._sn||0))*.4;car._tn=(car._tn||0)+(rpmT-(car._tn||0))*.3;
 const top=mx*3.6,ls=Math.ceil(top/8/20)*20,vmax=Math.ceil(top/ls)*ls,A0=135*Math.PI/180,SW=270*Math.PI/180;
 const dial=(c,val,max,lab,step,minor,red,unit,fmt)=>{const[cx,cy,pp]=c,r=.07*sc*pp;if(r<5)return;ctx.save();ctx.beginPath();ctx.arc(cx,cy,r,0,7);ctx.fillStyle='#070a0e';ctx.fill();ctx.lineWidth=Math.max(1,r*.07);ctx.strokeStyle='#9aa5b1';ctx.stroke();
  const an=x=>A0+SW*Math.min(1,Math.max(0,x/max));
  if(red){ctx.beginPath();ctx.arc(cx,cy,r*.86,an(red),an(max));ctx.strokeStyle='#d8392f';ctx.lineWidth=r*.07;ctx.stroke();}
  for(let x=0;x<=max+.001;x+=minor){const a=an(x),mj=Math.abs(x/step-Math.round(x/step))<.001,r0=r*(mj?.74:.82);ctx.beginPath();ctx.moveTo(cx+Math.cos(a)*r0,cy+Math.sin(a)*r0);ctx.lineTo(cx+Math.cos(a)*r*.92,cy+Math.sin(a)*r*.92);ctx.strokeStyle=mj?'#f2f4f6':'#7d8791';ctx.lineWidth=Math.max(1,r*(mj?.04:.025));ctx.stroke();
   if(mj){ctx.font='700 '+Math.max(6,r*.2)+'px Arial';ctx.fillStyle='#e6eaee';ctx.textAlign='center';ctx.textBaseline='middle';ctx.direction='ltr';ctx.fillText(fmt?fmt(x):String(x),cx+Math.cos(a)*r*.58,cy+Math.sin(a)*r*.58);}}
  ctx.font='700 '+Math.max(6,r*.17)+'px Arial';ctx.fillStyle='#8fa0b0';ctx.textAlign='center';ctx.fillText(unit,cx,cy+r*.34);
  const a=an(val);ctx.beginPath();ctx.moveTo(cx-Math.cos(a)*r*.14,cy-Math.sin(a)*r*.14);ctx.lineTo(cx+Math.cos(a)*r*.86,cy+Math.sin(a)*r*.86);ctx.strokeStyle='#ff5a3c';ctx.lineWidth=Math.max(1.5,r*.05);ctx.stroke();
  ctx.beginPath();ctx.arc(cx,cy,r*.08,0,7);ctx.fillStyle='#222';ctx.fill();ctx.restore();};
 const Rr=P(sp[0]-.1,gy,gz),L=P(sp[0]+.1,gy,gz),C=P(sp[0],gy-.015,gz);if(!L||!Rr||!C)return;
 dial(Rr,car._sn,vmax,ls,ls,ls/4,0,'km/h');dial(L,car._tn*8,8,1,1,.5,6.4,'x1000 rpm');
 {const[cx,cy,pp]=C,r=.04*sc*pp;if(r<4)return;ctx.save();ctx.beginPath();ctx.arc(cx,cy,r,0,7);ctx.fillStyle='#070a0e';ctx.fill();ctx.lineWidth=Math.max(1,r*.07);ctx.strokeStyle='#9aa5b1';ctx.stroke();
  const f=Math.max(0,Math.min(1,car.fuel/car.st.fuel)),a=Math.PI*(1.15+.7*f);ctx.beginPath();ctx.moveTo(cx,cy+r*.15);ctx.lineTo(cx+Math.cos(a)*r*.8,cy+r*.15+Math.sin(a)*r*.8);ctx.strokeStyle='#ffd166';ctx.lineWidth=Math.max(1.2,r*.07);ctx.stroke();
  ctx.font='700 '+Math.max(6,r*.28)+'px Arial';ctx.textAlign='center';ctx.textBaseline='middle';ctx.direction='ltr';ctx.fillStyle='#8fa0b0';ctx.fillText('E',cx-r*.62,cy-r*.15);ctx.fillText('F',cx+r*.62,cy-r*.15);
  ctx.font='800 '+Math.max(8,r*.62)+'px Arial';ctx.fillStyle=on?(car.speed<-.5?'#ffb15c':'#6fe0a0'):'#e5584f';ctx.fillText(car.speed<-.5?'R':(spd<.6?'N':String(g)),cx,cy+r*.52);
  const lp=(x,col,on_)=>{ctx.beginPath();ctx.arc(cx+x*r,cy-r*.62,r*.1,0,7);ctx.fillStyle=on_?col:'#1b2128';ctx.fill();};lp(-.5,'#ff3b30',car.fuel/car.st.fuel<.15);lp(0,'#ffb02e',car.engineHP<.35||car.bodyHP<.25);lp(.5,'#46e08a',!!car.lights);ctx.restore();}
 {const[cx,cy,pp]=Rr;ctx.save();ctx.font='800 '+Math.max(8,.034*sc*pp)+'px Arial';ctx.fillStyle=on?'#e8f1f8':'#3a4450';ctx.textAlign='center';ctx.textBaseline='middle';ctx.direction='ltr';ctx.fillText(String(Math.round(kmh)),cx,cy+.034*sc*pp);ctx.restore();}}
function drawHUD(){
 const car=curCar(),inCar=S.player.inCar>=0&&car;ctx.save();
 // أعلى الوسط: الوقت والمسافة
 const s=Math.max(0,-S.player.z);const biome=BIOME_NAME[biomeAt(s)];
 rrect(500,12,280,58,14,'rgba(8,12,18,.55)');txt(fmtClock(S.hour)+'  ·  '+periodName(S.hour),640,30,22,'#fff','center','700');
 txt(weatherName()+'  ·  '+biome+'  ·  '+AR((Math.max(S.dist,s)/1000).toFixed(1))+' كم',640,54,15,'#c8d0d8','center','500');
 // أعلى اليمين: المال + الخريطة
 txt('الرصيد: '+AR(Math.round(S.money))+' ريال',1262,24,20,'#ffe08a','right','700');drawMinimap();
 // الإشعارات
 let y=94;for(const m of S.msgs){const a=clamp(m.t/.6,0,1);ctx.globalAlpha=a;const w=Math.min(700,ctx.measureText(m.msg).width+60);rrect(640-w/2,y-17,w,34,17,'rgba(8,12,18,.7)');txt(m.msg,640,y+1,19,'#fff','center','600');y+=40;}ctx.globalAlpha=1;
 // الحالة الحيوية (أسفل اليسار)
 const vx=26,vy=630;rrect(vx-10,vy-34,214,118,14,'rgba(8,12,18,.5)');
 [['الراحة',1-S.fatigue],['الطعام',1-S.hunger],['الماء',1-S.thirst]].forEach((r,i)=>{txt(r[0],vx+190,vy-14+i*30,15,'#dbe3ea','right','600');bar(vx,vy-21+i*30,130,12,r[1],cond(r[1]));});
 // لوحة السيارة
 if(inCar){const _ck=S.cam.mode==='cockpit';if(_ck)ctx.globalAlpha=0;const spd=Math.abs(car.speed)*3.6;const gx=1040,gy=585;rrect(gx-20,gy-70,250,150,18,'rgba(8,12,18,.55)');
  ctx.font='800 64px Arial,sans-serif';ctx.fillStyle='#fff';ctx.textAlign='center';ctx.textBaseline='middle';ctx.direction='ltr';ctx.fillText(String(Math.round(spd)),gx+95,gy-24);
  txt('كم/س',gx+95,gy+18,16,'#aeb8c2','center','600');
  const mx=car._maxv||car.st.max,gearW=mx/5;let gear=car.speed<-.5?'R':(Math.abs(car.speed)<.6?'N':String(1+Math.min(4,Math.floor(Math.abs(car.speed)/gearW))));
  ctx.font='800 26px Arial,sans-serif';ctx.fillStyle=car.engineOn?'#6fe0a0':'#e5584f';ctx.fillText(gear,gx+200,gy-40);
  txt('الوقود',gx+222,gy+34,14,'#cfd6de','right','600');bar(gx+10,gy+28,130,10,car.fuel/car.st.fuel,cond(car.fuel/car.st.fuel*1.6));
  txt('المحرك',gx+222,gy+54,14,'#cfd6de','right','600');bar(gx+10,gy+48,130,10,car.engineHP,cond(car.engineHP));
  txt('الهيكل',gx+222,gy+74,14,'#cfd6de','right','600');bar(gx+10,gy+68,130,10,car.bodyHP,cond(car.bodyHP));
  txt(car.lights?'● الأضواء':'○ الأضواء',gx+200,gy-6,13,car.lights?'#ffe08a':'#7d8791','right','600');
  ctx.globalAlpha=1;if(S.cam.mode==='cockpit')drawCluster(car);
  if(car.fuel/car.st.fuel<.15&&Math.floor(S.t*2)%2===0)txt('الوقود منخفض!',640,640,26,'#ff7a6e','center','800');
  if(car.tires.some(t=>t<=.02))txt('أحد الإطارات مفرغ!',640,610,22,'#ffb15c','center','700');
  if(S.fatigue>.78&&Math.floor(S.t*3)%2===0)txt('⚠ أنت متعب جداً — توقف ونم',640,570,24,'#ffcf5c','center','800');}
 // التعليمات (prompts)
 let py=688;const pr=S.prompts.slice(0,5);for(let i=pr.length-1;i>=0;i--){const p=pr[i];ctx.font='600 20px '+FONT;const w=ctx.measureText(p.text).width+110;rrect(640-w/2,py-20,w,40,20,'rgba(8,12,18,.68)');chip(p.btn,640+w/2-34,py);txt(p.text,640+w/2-66,py+1,20,'#fff','right','600');py-=46;}
 // الهدف
 if(S.objective<6&&!S.menu){let o=OBJ[S.objective];if(S.objective===5)o+=' · المتبقي '+AR(Math.max(0,Math.round((DEST_M-Math.max(S.dist,-S.player.z))/1000)))+' كم';rrect(20,80,380,62,12,'rgba(8,12,18,.5)');txt('الهدف',384,96,13,'#ffd166','right','800');ctx.font='600 15px '+FONT;wrapTxt(o,384,118,350,19);}
 // شريط العمل
 if(S.work){const w=S.work;rrect(440,330,400,70,14,'rgba(8,12,18,.8)');txt(w.label,640,350,20,'#fff','center','700');bar(470,372,340,14,w.t/w.dur,'#4f86f7');}
 // تأثيرات
 const fat=clamp((S.fatigue-.62)/.38,0,1);if(fat>0){const g=ctx.createRadialGradient(640,360,260,640,360,760);g.addColorStop(0,'rgba(0,0,0,0)');g.addColorStop(1,'rgba(0,0,0,'+(fat*.75*(.75+.25*Math.sin(S.t*1.6)))+')');ctx.fillStyle=g;ctx.fillRect(0,0,1280,720);}
 if(S.micro>0){const a=Math.sin(clamp(S.micro/1.3,0,1)*PI);ctx.fillStyle='rgba(0,0,0,'+(.9*a)+')';ctx.fillRect(0,0,1280,720);}
 const sf=sleepFade();if(sf>0){ctx.fillStyle='rgba(0,0,0,'+sf+')';ctx.fillRect(0,0,1280,720);if(sf>.8)txt(S.sleeping.t>2.4?'صباح جديد…':'نوم…',640,360,34,'#fff','center','700');}
 if(S.menu)drawMenu();
 if(IN.n===0&&!S.paused){rrect(400,300,480,70,14,'rgba(120,20,20,.85)');txt('ذراع التحكم غير متصل',640,322,24,'#fff','center','800');txt('وصّل الذراع للمتابعة — السيارة متوقفة',640,350,15,'#ffd6d6','center','500');}
 if(S.paused){ctx.fillStyle='rgba(0,0,0,.55)';ctx.fillRect(0,0,1280,720);txt('اللعبة متوقفة',640,360,40,'#fff','center','800');}
 ctx.restore();}
function wrapTxt(t,x,y,w,lh){const words=t.split(' ');let line='';let yy=y;for(const wd of words){const test=line?line+' '+wd:wd;if(ctx.measureText(test).width>w&&line){txt(line,x,yy,15,'#fff','right','600');line=wd;yy+=lh;}else line=test;}if(line)txt(line,x,yy,15,'#fff','right','600');}
function drawMenu(){const m=S.menu,L=m.build();ctx.fillStyle='rgba(0,0,0,.5)';ctx.fillRect(0,0,1280,720);
 const x0=250,y0=70,w=780,h=580;rrect(x0,y0,w,h,22,'rgba(16,22,32,.96)','rgba(255,255,255,.14)');txt(m.title,x0+w-28,y0+38,28,'#fff','right','800');
 if(m.type==='vendor'){txt(m.tab===0?'◂ شراء':'بيع ▸',x0+160,y0+38,20,'#ffd166','center','700');txt('← → للتبديل بين الشراء والبيع',x0+160,y0+64,12,'#8d99a6','center','500');if(m.line){ctx.font='500 15px '+FONT;wrapTxt('«'+m.line+'»',x0+w-28,y0+72,w-340,20);}}
 const lx=x0+(m.info?300:30),lw=w-(m.info?330:60)-0;let y=y0+110;
 if(m.info){const inf=m.info();inf.forEach((r,i)=>{txt(r[0],x0+270,y0+120+i*40,16,'#dbe3ea','right','600');bar(x0+40,y0+112+i*40,170,14,r[1],cond(r[1]));});}
 if(m.hint)txt(m.hint,x0+w/2,y0+h-24,14,'#9fb0c0','center','500');
 const maxv=8,start=Math.max(0,Math.min(m.sel-3,L.length-maxv));
 for(let i=start;i<Math.min(L.length,start+maxv);i++){const it=L[i],sel=i===m.sel;const iy=y+(i-start)*56;
  rrect(lx,iy,lw,50,12,sel?'rgba(79,134,247,.38)':'rgba(255,255,255,.05)',sel?'#7fa8ff':null);
  txt(it.t,lx+lw-16,iy+(it.sub?17:25),19,it.en===false?'#76818d':'#fff','right','700');if(it.sub)txt(it.sub,lx+lw-16,iy+38,13,it.en===false?'#5f6a75':'#aeb9c4','right','500');}
 txt('↑ ↓ تنقّل   •   P1 تأكيد   •   P2 رجوع',x0+w/2,y0+h-12,13,'#7c8894','center','500');}
/* ================= قائمة الانتظار (اللوبي) ================= */
const LOBBY={sel:0,page:'main',eco:true,q:1,loadP:0,t:0};
const QUAL=[['منخفضة',.6,3],['متوسطة',.85,3],['عالية',1,4]];
function lobbyItems(){const has=!!loadSave();const L=[];if(has)L.push({t:'متابعة الرحلة',sub:'العودة لآخر نقطة حفظ',fn:()=>{LOBBY.desert=false;startGame(true);}});
 L.push({t:'رحلة سفر جديدة',sub:has?'طريق السفر من الكراج (يحذف الحفظ القديم)':'ابدأ من كراج السيارات القديم على طريق السفر',fn:()=>{LOBBY.desert=false;startGame(false);}});
 L.push({t:'رحلة الصحراء',sub:'ماب الصحراء المفتوح: كرفان جاهز، ذئاب، وجن بالليل (يحذف الحفظ القديم)',fn:()=>{LOBBY.desert=true;startGame(false);}});
 L.push({t:'طريقة اللعب والأزرار',sub:'أسماء أزرار جيرين لايت',fn:()=>{LOBBY.page='help';}});
 L.push({t:'وضع التوفير (٣٠ إطار): '+(LOBBY.eco?'مفعّل':'مغلق'),sub:'يقلل حرارة الجوال والبطارية',fn:()=>{LOBBY.eco=!LOBBY.eco;}});
 L.push({t:'تقسيم الشاشة (لاعبين): '+({off:'بدون',h:'أفقي — فوق وتحت',v:'عمودي — يمين ويسار'})[LOBBY.split||'off'],sub:'يلزم يدّين متصلتين — كل لاعب له سيارته وكاميرته',fn:()=>{const o=['off','h','v'];LOBBY.split=o[(o.indexOf(LOBBY.split||'off')+1)%3];try{if(window.GigenLite&&GigenLite.splitMode)GigenLite.splitMode(LOBBY.split);}catch(e){}}});
 L.push({t:'الخط: '+FONTS[FONT_I][0],sub:'يغيّر خط كل النصوص في اللعبة',fn:()=>{FONT_I=(FONT_I+1)%FONTS.length;FONT=FONTS[FONT_I][1];try{localStorage.setItem('mz_font',String(FONT_I));}catch(e){}}});
 L.push({t:'جودة الرسوم: '+QUAL[LOBBY.q][0],sub:'ينصح بالمتوسطة على الجوال',fn:()=>{LOBBY.q=(LOBBY.q+1)%3;applyQuality();}});
 L.push({t:'الصوت: '+(AU.on?'شغّال':'مغلق'),sub:'',fn:()=>{AU.on=!AU.on;if(AU.on)audioInit();else if(AU.ctx&&AU.master)AU.master.gain.value=0;}});return L;}
function applyQuality(){S.quality=QUAL[LOBBY.q][1];STREAM.R=QUAL[LOBBY.q][2];const w=LOBBY.q===0?960:1280,h=LOBBY.q===0?540:720;if(R.cv.width!==w){R.cv.width=w;R.cv.height=h;R.W=w;R.H=h;}}
function drawLobbyBg(dt){LOBBY.t+=dt;const a=LOBBY.t*.12+.6;const cx=-18,cz=22;
 CAMV.x=cx+Math.cos(a)*34;CAMV.z=cz+Math.sin(a)*34;CAMV.y=groundAt(CAMV.x,CAMV.z)+5.5;CAMV.tx=-30;CAMV.ty=2;CAMV.tz=22;CAMV.fov=58;CAMV.near=.25;
 renderScene(ENVC,CAMV);ctx.drawImage(R.cv,0,0,1280,720);}
function drawLobby(dt){drawLobbyBg(dt);ctx.fillStyle='rgba(4,8,14,.55)';ctx.fillRect(0,0,1280,720);
 ctx.font='900 92px Arial,sans-serif';ctx.fillStyle='#fff';ctx.textAlign='center';ctx.textBaseline='middle';ctx.direction='ltr';ctx.fillText('MILE ZERO',640,150);
 txt('رحلة السفر الطويل',640,214,30,'#ffd166','center','700');
 if(LOBBY.page==='help'){rrect(300,260,680,400,22,'rgba(16,22,32,.92)','rgba(255,255,255,.14)');txt('الأزرار (أسماء جيرين لايت)',950,292,24,'#fff','right','800');
  const rows=[['العصا اليسرى','المشي / توجيه السيارة'],['العصا اليمنى','الكاميرا / النظر حول السيارة'],['B2','تسارع للأمام'],['B1','فرامل / رجوع للخلف (وركض على القدمين)'],['P1','تكبيس الأنوار (ضغطة سريعة)'],['A2 (واقف)','تشغيل/إيقاف المحرك'],['P3 (أثناء القيادة)','فرامل اليد'],['P1','تفاعل: ركوب، التقاط، تأكيد (وتكبيس الأنوار داخل السيارة)'],['P2','نزول من السيارة / رجوع'],['P3','غطاء المحرك والإصلاح / الصندوق / تعبئة الوقود'],['P4','الحقيبة'],['A1','الأضواء'],['S1','البوق'],['S2','تبديل الكاميرا: خارجية / داخل السيارة'],['M1','النوم (ليلاً والسيارة متوقفة)']];
  rows.forEach((r,i)=>{const y=330+i*23;chip(r[0].length>2&&!/^[A-Z0-9]+$/.test(r[0])?'—':r[0].split(' ')[0],900,y);txt(r[1],855,y,17,'#e3e9ef','right','500');if(!/^[A-Z0-9]+$/.test(r[0].split(' ')[0]))txt(r[0],940,y,16,'#ffd166','right','700');});
  txt('P2 للرجوع',640,650,15,'#9fb0c0','center','500');return;}
 // لوحة قائمة الانتظار
 rrect(60,260,380,300,20,'rgba(16,22,32,.85)','rgba(255,255,255,.14)');txt('قائمة الانتظار',420,292,24,'#fff','right','800');
 const n=Math.max(IN.n,window.GigenLite&&GigenLite.players?Math.min(8,GigenLite.players()):0);
 txt('اللاعبون المتصلون بالأذرع: '+AR(n),420,326,17,n>0?'#7be0a8':'#ff8a80','right','600');
 for(let i=0;i<4;i++){const y=366+i*42;rrect(80,y-16,340,34,10,i<n?'rgba(79,134,247,.28)':'rgba(255,255,255,.05)');txt('اللاعب '+AR(i+1)+(i===0?' (أنت)':''),404,y+1,17,i<n?'#fff':'#6d7884','right','600');txt(i<n?'متصل ✔':'بانتظار ذراع…',100,y+1,15,i<n?'#7be0a8':'#6d7884','left','600');}
 txt('لعبة فردية — لاعب واحد',420,540,14,'#91a0ae','right','500');
 // القائمة الرئيسية
 const L=lobbyItems();if(LOBBY.sel>=L.length)LOBBY.sel=L.length-1;
 L.forEach((it,i)=>{const y=262+i*62,sel=i===LOBBY.sel;rrect(540,y,680,54,14,sel?'rgba(79,134,247,.42)':'rgba(16,22,32,.8)',sel?'#7fa8ff':'rgba(255,255,255,.12)');
  txt(it.t,1200,y+(it.sub?19:27),24,'#fff','right','800');if(it.sub)txt(it.sub,1200,y+41,14,'#aeb9c4','right','500');if(sel)chip('P1',580,y+27);});
 if(IN.n===0){rrect(460,600,360,48,12,'rgba(120,20,20,.85)');txt('وصّل ذراع التحكم لبدء اللعب',640,625,20,'#fff','center','700');}
 else txt('↑ ↓ للتنقل   •   P1 للاختيار',640,640,16,'#c3ccd5','center','500');
 if(LOBBY.err)txt(LOBBY.err,640,690,16,'#ff8a80','center','600');}
function lobbyInput(){if(LOBBY.page==='help'){if(IN.e[B.P2]||IN.e[B.P1])LOBBY.page='main';return;}const L=lobbyItems();if(IN.mu)LOBBY.sel=(LOBBY.sel-1+L.length)%L.length;if(IN.md)LOBBY.sel=(LOBBY.sel+1)%L.length;if(IN.e[B.P1]){audioInit();L[LOBBY.sel].fn();}}
/* ================= بدء اللعبة ================= */
function startGame(cont){audioInit();S.screen='loading';LOBBY.loadP=0;LOBBY.cont=cont;
 if(cont){const d=loadSave();if(d)applySave(d);else cont=false;}
 if(!cont){try{localStorage.removeItem(SAVE_KEY);}catch(e){}_memSave=null;
  const sp=WLD.tiles.get(tkey(-1,0)).spawnPoint;Object.assign(S.player,{x:sp.x,z:sp.z,y:groundAt(sp.x,sp.z),yaw:sp.yaw,inCar:-1,vx:0,vz:0});S.cur=-1;S.money=650;S.inv={food:1,water:1};S.hour=7.2;S.day=1;S.fatigue=.1;S.hunger=.1;S.thirst=.1;S.objective=0;S.dist=0;S.taken={};
  // أعد تهيئة سيارات الكراج (لا تحذف سيارات المعرض)
  S.cars=S.cars.filter(c=>c.sale);S.spawned={};for(const c of S.cars)S.spawned[c.id]=1;for(const T of WLD.tiles.values())onTileBuilt(T);
  const A0=S.cars.find(c=>c.id==='g:A');if(A0){A0.battery=true;A0.batCharge=.95;A0.fuel=Math.max(A0.fuel,32);A0.owned=true;A0.engineOn=true;A0.engineHP=Math.max(A0.engineHP,.9);A0.bodyHP=Math.max(A0.bodyHP,.8);A0.tires=[.9,.9,.9,.9];
   const ia=S.cars.indexOf(A0);S.cur=ia;S.player.inCar=ia;S.player.x=A0.x;S.player.z=A0.z;S.inv={food:2,water:2,jerrycan:1,tools:1};S.objective=3;}}
 S.cam.init=false;S.cam.mode='cockpit';S.cam.fp=0;S.cam.pitch=.25;S.cam.yaw=S.player.yaw;S.traffic=[];S.menu=null;S.work=null;S.anim=null;S.sleeping=null;S.W.next=60;}
function loadingStep(dt){streamUpdate(S.player.x,S.player.z,false);let have=0,need=0;const cx=Math.floor(S.player.x/TILE),cz=Math.floor(S.player.z/TILE);
 for(let a=-1;a<=1;a++)for(let b=-1;b<=1;b++){need++;const t=WLD.tiles.get(tkey(cx+a,cz+b));if(t&&t.lod===0)have++;}
 LOBBY.loadP=have/need;ctx.fillStyle='#0b1018';ctx.fillRect(0,0,1280,720);
 ctx.font='900 70px Arial,sans-serif';ctx.fillStyle='#fff';ctx.textAlign='center';ctx.direction='ltr';ctx.fillText('MILE ZERO',640,260);
 txt('جارٍ تجهيز العالم…',640,340,26,'#ffd166','center','700');bar(390,380,500,16,LOBBY.loadP,'#4f86f7');txt('نصيحة: القيادة المتعبة خطرة — نم ليلاً عندما تتوقف',640,440,17,'#9fb0c0','center','500');
 if(have>=need){S.screen='play';S.player.y=groundAt(S.player.x,S.player.z);if(LOBBY.desert&&!LOBBY.cont){LOBBY.desert=false;desertStart();}savePersist();S.autosave=20;if(!S.inDesert)toast('معرض السيارات بعد '+AR(Math.round(blockInfo(1).sc))+' م — النقطة الحمراء «م»',6);}}
const LBL={shop:['بقالة','#2f9a62'],parts:['محل سيارات','#d9822b'],dealer:['معرض السيارات','#d64f4f']};
function cruiseCtl(c,thr,brk,hand){if(!S.cruise||S.cruiseCar!==c)return[thr,brk];
 if(brk>.1||hand||!c.engineOn||Math.abs(c.speed)<5||c.bodyHP<.02){S.cruise=0;toast('أُلغي مثبّت السرعة',1.6);return[thr,brk];}
 const e=S.cruiseV-c.speed;let t=clamp(e*.35,0,1);const b=e<-4?clamp(-e*.08,0,.4):0;if(thr>t)t=thr;return[t,b];}
function drawCollapse(){if(!(S.collapse>0))return;const a=Math.min(1,S.collapse/1.2,(4-S.collapse)/.6);ctx.fillStyle='rgba(0,0,0,'+(.88*Math.max(0,a))+')';ctx.fillRect(0,0,1280,720);if(a>.5)txt('أُغمي عليك…',640,350,40,'#fff','center','800');}
function drawEnding(){if(!S.ending)return;if(IN.e[B.P1]||IN.e[B.P2]){S.ending=0;toast('تقدر تكمل القيادة بحرية — الطريق ما ينتهي',3.5);return;}
 ctx.fillStyle='rgba(6,10,16,.78)';ctx.fillRect(0,0,1280,720);rrect(340,130,600,460,24,'rgba(18,26,38,.96)','rgba(224,160,48,.7)');
 txt('🏔️ وصلت قمة الجبل',640,200,40,'#e0a030','center','800');txt('الرحلة الكبرى اكتملت',640,246,22,'#dbe3ea','center','600');
 const km=Math.round(Math.max(S.dist,-S.player.z)/1000);
 [['المسافة المقطوعة',AR(km)+' كم'],['الأيام على الطريق',AR(S.endDay||S.day)],['رصيدك الآن',AR(Math.round(S.money))+' ريال'],['مكافأة الوصول','٥٠٠٠ ريال']].forEach((r,i)=>{txt(r[0],900,330+i*54,22,'#9fb0c0','right','600');txt(r[1],380,330+i*54,26,'#fff','left','800');});
 txt('اضغط P1 لمتابعة القيادة بحرية',640,560,22,'#fff','center','700');}
function drawDetourHUD(){if(S.screen!=='play')return;const car=curCar(),inCar=S.player.inCar>=0&&car,p=inCar?car:S.player,s=-p.z,k0=Math.floor(s/BLK);let b=null;
 for(let k=k0;k<=k0+2;k++){const q=blockInfo(k);if(q.kind==='detour'&&q.sc-s>-CLOSE_HALF&&q.sc-s<1300){b=q;break;}}if(!b)return;
 const tz=-(b.sc),tx=roadX(tz)+detourOff(b.sc,b.side,b.sc),ang=Math.atan2(CAMV.tx-CAMV.x,CAMV.tz-CAMV.z),tg=Math.atan2(tx-p.x,tz-p.z);let rel=tg-ang;while(rel>PI)rel-=TAU;while(rel<-PI)rel+=TAU;
 const d=Math.max(0,Math.round(b.sc-60-s));ctx.save();ctx.translate(640,124);rrect(-150,-6,300,84,16,'rgba(8,12,18,.62)');
 ctx.save();ctx.translate(-100,36);ctx.rotate(-rel);ctx.fillStyle='#ffcc00';ctx.beginPath();ctx.moveTo(0,-26);ctx.lineTo(20,6);ctx.lineTo(7,6);ctx.lineTo(7,24);ctx.lineTo(-7,24);ctx.lineTo(-7,6);ctx.lineTo(-20,6);ctx.closePath();ctx.fill();ctx.restore();
 txt('⚠ الطريق مغلق',50,20,20,'#ffcc00','center','700');txt(d>0?'تحويلة بعد '+AR(d)+' م':'اتبع المسار الترابي',50,52,16,'#fff','center','600');ctx.restore();}
function drawWorldLabels(){if(S.screen!=='play'||!R.vpAbs||!R.camAbs)return;const cam=R.camAbs,out=[];
 for(const T of WLD.tiles.values()){if(!T.inter)continue;for(const it of T.inter){if(it.kind!=='vendor'||!LBL[it.vk])continue;const d=Math.hypot(it.x-cam[0],it.z-cam[2]);if(d<110)out.push([it,d]);}}
 ctx.save();ctx.textAlign='center';ctx.textBaseline='middle';ctx.font='700 17px Arial';
 for(const[it,d]of out){const v=R.vpAbs,x=it.x,y=(it.y||0)+4.8,z=it.z,cx=v[0]*x+v[4]*y+v[8]*z+v[12],cy=v[1]*x+v[5]*y+v[9]*z+v[13],cw=v[3]*x+v[7]*y+v[11]*z+v[15];if(cw<=.5)continue;
  const sx=(cx/cw*.5+.5)*1280,sy=(1-(cy/cw*.5+.5))*720;if(sx<-100||sx>1380||sy<0||sy>720)continue;const L=LBL[it.vk],w=ctx.measureText(L[0]).width+28;ctx.globalAlpha=clamp(1-(d-60)/50,.35,1);rrect(sx-w/2,sy-15,w,30,15,L[1]);ctx.fillStyle='#fff';ctx.fillText(L[0],sx,sy+1);}
 ctx.restore();}
let _vigC=null;function vignette(){if(!_vigC){_vigC=document.createElement('canvas');_vigC.width=640;_vigC.height=360;const x=_vigC.getContext('2d'),g=x.createRadialGradient(320,180,130,320,180,390);g.addColorStop(0,'rgba(0,0,0,0)');g.addColorStop(1,'rgba(0,0,0,.38)');x.fillStyle=g;x.fillRect(0,0,640,360);}ctx.drawImage(_vigC,0,0,1280,720);}
/* ================= الأحداث والحيوانات والراديو ================= */
const FUN={radio:false,st:0,vol:1,bt:0,note:0,amb:1,wh:0,an:[],t:14,mesh:null,warn:0};
function camelMesh(){if(FUN.mesh)return FUN.mesh;const mb=new MB(),c='#b8935a',d='#9c7a44';
 mb.box(0,1.55,0,.9,.95,2.1,c,MAT.flat);mb.sphere(0,2.25,-.1,.45,.5,.55,3,6,d,MAT.flat);
 for(const[x,z]of[[-.3,.8],[.3,.8],[-.3,-.8],[.3,-.8]]){mb.box(x,.55,z,.2,1.1,.22,d,MAT.flat);mb.box(x,.05,z,.26,.1,.3,'#4a3a28',MAT.flat);}
 mb.box(0,2.1,1.2,.32,.55,.34,c,MAT.flat);mb.box(0,2.6,1.4,.3,.6,.32,c,MAT.flat);mb.box(0,3.0,1.62,.34,.34,.5,d,MAT.flat);mb.box(0,1.75,-1.2,.1,.7,.1,d,MAT.flat);
 return FUN.mesh=mb.finish(R.gl);}
function addTruckDetail(m,t){const d=new MB(),F=MAT.flat,Mt=MAT.metal,bx=(x,y,z,a,b,c,col,mt)=>d.box(x,y,z,a,b,c,col,mt||F),X=1.225;
 if(t==='truck'){
  for(const s of[-1,1]){const x=s*(X+.012);bx(x,1.7,-1.1,.02,.14,6.1,'#c8372d');bx(x,1.5,-1.1,.02,.06,6.1,'#1f4e9c');bx(x,3.5,-1.1,.02,.05,6.1,'#c8372d');
   for(const z of[-3.9,1.7])bx(x,1.15,z,.02,.14,.1,'#e8e8e8');
   bx(s*(X-.02),.42,-3.35,.04,.5,.55,'#111');bx(s*1.0,.55,-3.0,.06,.1,.1,'#111');}
  bx(0,2.7,-4.226,2.2,.01,.01,'#333');for(const s of[-1,1]){bx(s*1.2,2.35,-4.226,.04,2.4,.01,'#2a2c2f');bx(s*.12,2.3,-4.236,.035,.55,.03,'#cfd3d6');}
  bx(0,1.12,-4.228,2.3,.08,.01,'#e8e8e8');for(let i=0;i<9;i++)bx(-1.05+i*.26,1.12,-4.232,.12,.08,.01,'#c8372d');
  bx(0,.95,-4.235,.5,.14,.02,'#f2f2e8');bx(0,.6,-4.3,2.3,.22,.14,'#2b2d31');
  for(const s of[-1,1]){bx(s*1.1,3.76,-4.15,.12,.06,.04,'#ffb02e');bx(s*1.1,3.76,2.0,.12,.06,.04,'#ffb02e');}
  bx(0,3.76,2.0,.12,.06,.04,'#ffb02e');
  d.cyl('z',-(X+.18),.85,.2,.3,1.4,12,'#8c9298',Mt,'#6b7075');bx(X+.17,.85,.3,.3,.45,1.3,'#5a5f65',Mt);}
 else{
  for(let z=-3.7;z<=1.6;z+=.85)d.cyl('z',0,2.25,z,1.195,.07,18,'#7f858a',Mt,'#7f858a');
  bx(0,3.45,-1.1,.55,.04,5.7,'#6b6f73',Mt);for(const z of[-.1,-2.5])d.cyl('y',0,3.52,z,.3,.14,12,'#9aa0a5',Mt,'#7f858a');
  for(const s of[-1,1]){bx(s*.27,2.35,-4.25,.05,2.2,.04,'#5b5f63',Mt);}
  for(let i=0;i<7;i++)bx(0,1.35+i*.32,-4.25,.54,.04,.04,'#5b5f63',Mt);
  bx(0,.6,-4.3,2.3,.22,.14,'#2b2d31');bx(0,.95,-4.235,.5,.14,.02,'#f2f2e8');
  bx(X+.12,.85,.3,.3,.45,1.3,'#5a5f65',Mt);d.cyl('z',-(X+.18),.85,.2,.3,1.4,12,'#8c9298',Mt,'#6b7075');
  for(const s of[-1,1])bx(s*(1.0),.42,-3.35,.04,.5,.55,'#111');
  bx(1.19,2.9,-.2,.02,.5,.5,'#e08a1c');}
 m.detail=d.finish(R.gl);}
function addBusDetail(m){const d=new MB(),D=m.dims,hw=D.W/2,Z=D.L/2,H=3.4,G='#16222e',F=MAT.flat;const bx=(x,y,z,a,b,c,col,mt)=>d.box(x,y,z,a,b,c,col,mt||F);
 for(const sx of[-1,1]){const x=sx*(hw+.012);
  for(let i=0;i<9;i++)bx(x,2.2,-Z+1.0+i*(Z*2-2.2)/8.0,.02,1.05,(Z*2-2.2)/8.0-.16,G,MAT.pane);
  bx(x,1.22,0,.025,.2,D.L-.5,'#c8372d');bx(x,.98,0,.025,.1,D.L-.5,'#1f4e9c');
  bx(sx*(hw+.3),2.15,Z-.7,.07,.55,.06,'#1c1d20');bx(sx*(hw+.34),2.15,Z-.72,.03,.45,.14,'#9fb3c4');}
 bx(hw+.014,1.75,Z-1.3,.02,1.9,.95,G,MAT.pane);bx(hw+.02,1.75,Z-1.3,.02,.04,.97,'#d9d9d9');
 bx(0,2.2,Z+.012,D.W-.3,1.35,.02,G,MAT.pane);bx(0,3.05,Z+.014,1.7,.26,.02,'#ffb02e');
 for(const sx of[-1,1]){bx(sx*.95,.78,Z+.012,.38,.2,.02,'#fff3c4');bx(sx*.95,.78,-Z-.012,.34,.18,.02,'#d42a2a');}
 bx(0,.55,Z+.03,D.W+.02,.22,.07,'#2b2d31');bx(0,.55,-Z-.03,D.W+.02,.22,.07,'#2b2d31');
 bx(0,2.3,-Z-.012,D.W-.6,1.0,.02,G,MAT.pane);bx(0,1.0,-Z-.012,1.5,.55,.02,'#1c1d20');
 bx(0,H+.1,1.8,1.3,.24,2.3,'#d8dadd');bx(0,H+.1,-1.9,1.3,.24,2.0,'#d8dadd');
 m.detail=d.finish(R.gl);}
function addVanDetail(m){const d=new MB(),D=m.dims,hw=D.W/2,Z=D.L/2,H=D.H,F=MAT.flat;const bx=(x,y,z,a,b,c,col,mt)=>d.box(x,y,z,a,b,c,col,mt||F);
 for(const sx of[-1,1]){const x=sx*(hw+.012);bx(x,.88,0,.025,.12,D.L-.4,'#2a2d31');bx(x,.78,0,.025,.05,D.L-.4,'#c8372d');
  for(const z of[.55,-.35,-1.45])bx(x,(H+.55)/2,z,.05,H-.55,.1,'#26292d');bx(x,.6,-.35,.03,.9,.02,'#3a3d42');
  bx(sx*(hw+.32),1.15,Z-.75,.07,.4,.06,'#1c1d20');bx(sx*(hw+.36),1.15,Z-.77,.03,.32,.12,'#9fb3c4');
  bx(sx*(hw-.2),H+.08,0,.05,.07,D.L-.8,'#2a2d31');}
 for(const z of[1.4,.5,-.4,-1.3])bx(0,H+.1,z,D.W-.3,.04,.07,'#2a2d31');
 bx(0,.38,Z+.05,D.W+.04,.28,.14,'#2b2d31');bx(0,.38,-Z-.05,D.W+.04,.28,.14,'#2b2d31');
 for(const sx of[-1,1]){bx(sx*.68,.72,Z+.01,.32,.14,.02,'#fff3c4');bx(sx*.78,.78,-Z-.01,.2,.3,.02,'#d42a2a');}
 bx(0,.62,Z+.012,.9,.22,.02,'#1c1d20');
 m.detail=d.finish(R.gl);}
function wb(mb,cx,cy,cz,w,h,d,c,m,hole){if(!hole){mb.box(cx,cy,cz,w,h,d,c,m);return;}
 const ax=d>w?'z':'x',lo=ax==='z'?cz-d/2:cx-w/2,hi=ax==='z'?cz+d/2:cx+w/2,y0=cy-h/2,y1=cy+h/2,u0=hole[0],u1=hole[1],v0=hole[2],v1=hole[3];
 const pc=(a,b,ya,yb)=>{if(b-a<.002||yb-ya<.002)return;if(ax==='z')mb.box(cx,(ya+yb)/2,(a+b)/2,w,yb-ya,b-a,c,m);else mb.box((a+b)/2,(ya+yb)/2,cz,b-a,yb-ya,d,c,m);};
 pc(lo,hi,y0,v0);pc(lo,hi,v1,y1);pc(lo,u0,v0,v1);pc(u1,hi,v0,v1);}
function scaleCaravan(m){if(m._ks)return;m._ks=1;const k=CK,sc=a=>a&&a.length?a.map(v=>v*k):a;
 for(const n of['eye','doorPos','seatPos','hoodPos','trunkPos','fuelPos','batPos','headPos'])if(m[n])m[n]=sc(m[n]);
 for(const n in m.dims)if(typeof m.dims[n]==='number')m.dims[n]*=k;}
function addCamper(m,paint){const col=(typeof paint==='string'&&paint[0]==='#')?paint:'#e8e8e8',W='#2a3b4a',P=MAT.paint,F=MAT.flat,PN=MAT.pane,E=MAT.emit;
 const a=new MB();
 // ===== الهيكل الخارجي =====
 a.box(0,.70,-1.62,2.0,.08,2.15,'#5a4a38',F);wb(a,.99,1.78,-1.62,.06,2.08,2.15,col,P,[-1.85,-.95,1.6,2.2]);wb(a,0,1.78,-2.69,2.08,2.08,.06,col,P,[-.5,.5,1.6,2.2]);a.box(0,1.49,-.55,2.0,1.5,.06,col,P);
 wb(a,-.99,1.78,-2.22,.06,2.08,.94,col,P,[-2.55,-1.85,1.6,2.2]);a.box(-.99,1.78,-.7,.06,2.08,.3,col,P);a.box(-.99,2.61,-1.3,.06,.42,.9,col,P);a.box(0,2.87,-1.62,2.1,.1,2.25,col,P);
 a.box(0,2.28,.05,2.0,.08,1.3,'#5a4a38',F);a.box(.99,2.45,.05,.06,.8,1.3,col,P);a.box(-.99,2.45,.05,.06,.8,1.3,col,P);wb(a,0,2.45,.72,2.08,.8,.06,col,P,[-.6,.6,2.3,2.7]);a.box(0,2.87,.05,2.1,.1,1.5,col,P);
 a.box(1.03,1.9,-1.4,.02,.6,.9,W,PN);a.box(-1.03,1.9,-2.2,.02,.5,.6,W,PN);a.box(0,1.9,-2.73,.9,.5,.02,W,PN);a.box(0,2.5,.76,1.2,.4,.02,W,PN);
 a.box(0,3.0,-1.6,.9,.16,.55,'#e6e6e6',F);a.box(.5,2.95,-2.3,.4,.08,.4,'#cfcfcf',F);
 for(const sx of[-.8,.8])a.box(sx,1.75,-2.74,.04,2.0,.04,'#9a9a9a',F);for(let y=.95;y<2.7;y+=.3)a.box(0,y,-2.75,1.6,.03,.04,'#9a9a9a',F);
 // ===== تفاصيل خارجية =====
 const SK='#8f959c',BK='#1b1d20',ACC='#b0412f';
 const strip=(y,h,t,c)=>{a.box(1.016+t/2-.006,y,-1.62,t,h,2.17,c,F);a.box(-1.016-t/2+.006,y,-2.22,t,h,.94,c,F);a.box(-1.016-t/2+.006,y,-.7,t,h,.3,c,F);a.box(0,y,-2.716-t/2+.006,2.1,h,t,c,F);};
 strip(.93,.38,.02,SK);strip(1.2,.06,.014,ACC);strip(1.3,.02,.012,'#e8e8e8');
 const ext=(sx,cz,w,h,y)=>{const x=sx*1.036;for(const dy of[-1,1])a.box(x,y+dy*(h/2+.02),cz,.035,.045,w+.09,BK,F);for(const dz of[-1,1])a.box(x,y,cz+dz*(w/2+.02),.035,h+.09,.045,BK,F);};
 ext(1,-1.4,.9,.6,1.9);ext(-1,-2.2,.6,.5,1.9);
 for(const dy of[-1,1])a.box(0,1.9+dy*.27,-2.745,.99,.045,.035,BK,F);for(const dx of[-1,1])a.box(dx*.47,1.9,-2.745,.045,.59,.035,BK,F);
 for(const dy of[-1,1])a.box(0,2.5+dy*.22,.775,1.29,.045,.035,BK,F);for(const dx of[-1,1])a.box(dx*.62,2.5,.775,.045,.49,.035,BK,F);
 a.box(.92,2.945,-1.62,.03,.03,2.2,'#9a9a9a',F);a.box(-.92,2.945,-1.62,.03,.03,2.2,'#9a9a9a',F);
 a.box(-.45,2.94,-2.05,.7,.025,1.0,'#1b2a4a',F);a.box(-.45,2.955,-2.05,.7,.004,.012,'#9aa8c4',F);for(let i=-.3;i<=.31;i+=.2)a.box(-.45+i,2.955,-2.05,.012,.004,1.0,'#9aa8c4',F);
 a.cyl('y',0,3.09,-1.6,.16,.02,14,'#8a8f94',F,true);
 for(const sx of[-1,1])a.box(sx*.92,1.0,-2.727,.14,.2,.02,'#b3261e',F);
 for(const x of[-.3,0,.3])a.box(x,2.86,-2.727,.08,.04,.02,'#e0a31a',F);
 for(const x of[-.8,-.4,0,.4,.8])a.box(x,2.86,.765,.1,.04,.02,'#e0a31a',F);
 a.box(1.018,1.1,-2.15,.014,.5,.55,'#7a7f86',F);a.box(1.028,1.1,-1.95,.014,.05,.12,'#ddd',F);a.cyl('x',1.025,1.5,-2.55,.05,.02,10,'#9a9a9a',F,true);
 a.box(-1.17,.62,-1.3,.34,.04,.7,'#444',F);a.box(-1.03,.66,-1.3,.06,.06,.6,'#333',F);
 a.box(-1.09,2.78,-1.3,.09,.08,1.0,'#cfcfcf',F);
 for(const sx of[-.95,.95])a.box(sx,.52,-2.6,.06,.26,.06,'#444',F);
 // ===== الداخل: تبطين وأرضية وسقف =====
 const WOOD='#8a6a45',DK='#6e5232',CREAM='#efe7d6',STEEL='#b9c2c9',DARK='#1d1d1f',LEA='#9a5a3a',CAB='#d9d2c3',TOP='#a89a82',FR='#f4f4f4';
 const lin=(cx,cz,w,d,top,hole)=>{const t=top||2.80,hU=t-1.37;a.box(cx,1.06,cz,w,.56,d,WOOD,F);a.box(cx,1.355,cz,w+.004,.03,d+.004,DK,F);wb(a,cx,1.37+hU/2,cz,w,hU,d,CREAM,F,hole);};
 lin(.948,-1.61,.02,2.02,0,[-1.8,-1.0,1.7,2.2]);lin(-.948,-2.2,.02,.84,0,[-2.48,-1.92,1.65,2.15]);lin(-.948,-.71,.02,.22);lin(0,-2.648,1.88,.02,0,[-.43,.43,1.65,2.15]);lin(0,-.592,1.88,.02,2.24);
 a.box(0,.746,-1.62,1.9,.012,2.05,WOOD,F);for(let z=-2.6;z<-.6;z+=.25)a.box(0,.753,z,1.9,.004,.012,DK,F);
 a.box(-.05,.757,-1.2,.8,.006,.9,'#7a3f3a',F);a.box(-.05,.761,-1.2,.7,.004,.8,'#9a5a4a',F);
 a.box(0,2.812,-1.62,1.88,.012,2.02,'#f4f0e6',F);for(let x=-.7;x<=.71;x+=.35)a.box(x,2.805,-1.62,.03,.01,2.02,'#c9b79a',F);
 a.box(0,2.8,-2.25,.42,.02,.42,'#d9d9d9',F);a.box(0,2.79,-2.25,.34,.01,.34,'#9fb7c9',F);
 a.cyl('y',0,2.8,-1.45,.12,.025,14,'#f5f5f0',F,true);a.cyl('y',0,2.79,-1.45,.09,.01,14,'#fff3b0',E,true);
 // إطار الباب من الداخل
 a.box(-.946,1.57,-1.76,.03,1.66,.03,FR,F);a.box(-.946,1.57,-.84,.03,1.66,.03,FR,F);a.box(-.946,2.41,-1.3,.03,.03,.95,FR,F);
 // نوافذ داخلية + ستائر
 const winSide=(sx,cz,w,h,y)=>{const xg=sx*.934,xf=sx*.930,xc=sx*.921;
  for(const dy of[-1,1])a.box(xf,y+dy*h/2,cz,.012,.03,w+.06,FR,F);
  for(const dz of[-1,1])a.box(xf,y,cz+dz*(w/2+.015),.012,h+.03,.03,FR,F);
  a.box(xf,y,cz,.012,.02,w,FR,F);
  for(const dz of[-1,1])a.box(xc,y+.03,cz+dz*w*.38,.012,h+.2,w*.26,'#b84a3a',F);
  a.cyl('z',sx*.917,y+h/2+.13,cz,.012,w+.22,6,'#555',F,true);};
 const winRear=(cx,w,h,y)=>{
  for(const dy of[-1,1])a.box(cx,y+dy*h/2,-2.63,w+.06,.03,.012,FR,F);
  for(const dx of[-1,1])a.box(cx+dx*(w/2+.015),y,-2.63,.03,h+.03,.012,FR,F);
  a.box(cx,y,-2.629,w,.02,.012,FR,F);
  for(const dx of[-1,1])a.box(cx+dx*w*.38,y+.03,-2.619,w*.26,h+.2,.012,'#d8c9a8',F);
  a.cyl('x',cx,y+h/2+.13,-2.615,.012,w+.22,6,'#555',F,true);};
 winSide(1,-1.4,.8,.5,1.95);winSide(-1,-2.2,.56,.5,1.9);winRear(0,.86,.5,1.9);
 // ===== المطبخ (الجدار الأيمن) =====
 a.box(.71,1.39,-2.38,.5,1.3,.56,'#d7dbde',F);a.box(.71,1.57,-2.098,.46,.012,.006,'#8e969c',F);
 a.box(.50,1.30,-2.088,.025,.35,.025,'#555a60',F);a.box(.50,1.85,-2.088,.025,.25,.025,'#555a60',F);
 a.box(.62,1.72,-2.099,.04,.04,.004,'#c0392b',F);a.box(.76,1.62,-2.099,.05,.035,.004,'#2f6e63',F);
 a.box(.71,1.17,-1.65,.5,.86,.9,CAB,F);
 a.box(.456,1.17,-1.90,.012,.7,.4,'#c9b79a',F);a.box(.456,1.17,-1.40,.012,.7,.4,'#c9b79a',F);
 a.box(.45,1.40,-1.78,.02,.03,.10,'#777',F);a.box(.45,1.40,-1.52,.02,.03,.10,'#777',F);
 a.box(.71,1.62,-1.65,.54,.04,.94,TOP,F);
 a.box(.71,1.645,-1.95,.34,.006,.36,'#8d979e',F);a.cyl('y',.71,1.65,-1.95,.025,.004,8,'#333',F,true);
 a.cyl('y',.87,1.70,-1.95,.018,.12,8,'#c8cdd1',F,true);a.box(.80,1.76,-1.95,.15,.02,.02,'#c8cdd1',F);
 a.box(.71,1.645,-1.38,.4,.008,.44,'#222427',F);
 a.cyl('y',.71,1.652,-1.50,.075,.008,14,'#3a3d42',F,true);a.cyl('y',.71,1.652,-1.26,.075,.008,14,'#3a3d42',F,true);
 a.cyl('y',.71,1.657,-1.50,.03,.006,10,'#c0392b',F,true);a.cyl('y',.71,1.657,-1.26,.03,.006,10,'#c0392b',F,true);
 a.cyl('x',.452,1.50,-1.52,.02,.02,8,'#ccc',F,true);a.cyl('x',.452,1.50,-1.28,.02,.02,8,'#ccc',F,true);
 a.cyl('y',.71,1.74,-1.50,.08,.14,12,'#7d8a96',F,true);a.cyl('y',.71,1.69,-1.26,.07,.12,12,'#b9c2c9',F,true);
 a.box(.80,2.38,-1.975,.32,.55,.25,CAB,F);a.box(.639,2.38,-1.975,.012,.5,.22,'#c9b79a',F);a.box(.635,2.2,-1.975,.02,.1,.03,'#777',F);
 // خزانة أمامية + تلفاز
 a.box(.71,1.04,-.85,.5,.6,.5,CAB,F);a.box(.71,1.345,-.85,.54,.03,.54,TOP,F);a.box(.456,1.04,-.85,.012,.5,.4,'#c9b79a',F);a.box(.45,1.2,-.85,.02,.03,.1,'#777',F);
 a.box(.64,1.95,-.62,.56,.34,.03,DARK,F);a.box(.64,1.95,-.638,.52,.30,.004,'#0c1a2a',F);a.box(.64,1.77,-.63,.18,.02,.06,DARK,F);
 a.box(.58,1.40,-.86,.1,.09,.08,'#2f6e63',F);a.cyl('y',.86,1.44,-.86,.03,.12,8,'#e0a31a',F,true);
 // ===== ركن الجلوس (الجدار الأيسر الخلفي) =====
 a.box(-.58,.96,-2.40,.76,.44,.44,'#7a5436',F);a.box(-.58,1.2,-2.40,.74,.06,.42,LEA,F);a.box(-.58,1.45,-2.61,.74,.42,.06,LEA,F);
 a.box(-.74,.96,-1.99,.44,.44,.36,'#7a5436',F);a.box(-.74,1.2,-1.99,.42,.06,.34,LEA,F);a.box(-.91,1.42,-1.99,.06,.36,.34,LEA,F);
 a.box(-.45,1.36,-1.95,.52,.04,.62,'#c9a878',F);a.box(-.45,1.335,-1.95,.5,.01,.6,DK,F);
 a.cyl('y',-.45,1.04,-1.95,.03,.60,8,'#555',F,true);a.box(-.45,.755,-1.95,.2,.012,.2,'#555',F);
 a.cyl('y',-.35,1.42,-2.05,.03,.08,10,'#c0392b',F,true);a.cyl('y',-.5,1.385,-1.85,.07,.012,14,'#f2f2f2',F,true);a.box(-.55,1.39,-2.1,.12,.02,.16,'#2f6e63',F);
 // رف الجدار الخلفي
 a.box(.12,1.5,-2.615,.5,.03,.1,WOOD,F);a.box(-.02,1.56,-2.6,.1,.1,.08,'#c0392b',F);a.box(.12,1.58,-2.6,.12,.14,.08,'#2f6e63',F);a.cyl('y',.27,1.58,-2.6,.03,.12,8,'#e0a31a',F,true);
 // ===== الجدار الأمامي: سلم السرير العلوي + لوحة كهرباء + طفاية =====
 for(const sx of[-.6,-.3])a.cyl('y',sx,1.49,-.625,.02,1.5,8,'#9a9a9a',F,true);
 for(let y=.95;y<2.25;y+=.25)a.box(-.45,y,-.625,.3,.025,.025,'#9a9a9a',F);
 a.box(.05,1.7,-.612,.2,.26,.012,'#2b2f33',F);
 a.cyl('z',0,1.78,-.622,.012,.01,6,'#3fd06a',E,true);a.cyl('z',.05,1.78,-.622,.012,.01,6,'#e04040',E,true);a.cyl('z',.10,1.78,-.622,.012,.01,6,'#e0a31a',E,true);
 a.cyl('y',-.91,1.25,-.71,.05,.3,10,'#c0392b',F,true);a.box(-.91,1.43,-.71,.05,.05,.05,DARK,F);
 a.box(-.92,1.7,-.72,.04,.5,.2,'#3a4a2a',F);
 a.box(.935,1.95,-.82,.012,.36,.3,'#5a3a22',F);a.box(.931,1.95,-.82,.008,.30,.24,'#c9b79a',F);a.box(.929,1.98,-.82,.006,.12,.14,'#4a7a5a',F);
 a.box(-.8,2.0,-.625,.2,.2,.02,'#f4f4f4',F);a.box(-.8,2.0,-.637,.17,.17,.004,'#fff8e6',F);a.box(-.8,2.03,-.641,.012,.07,.004,DARK,F);a.box(-.775,2.0,-.641,.06,.012,.004,DARK,F);
 // السرير العلوي (فوق الكابينة)
 a.box(0,2.40,.05,1.7,.16,1.2,'#9db4c0',F);a.box(0,2.52,.5,.5,.1,.22,'#f2f2f2',F);a.box(0,2.485,-.2,1.6,.06,.6,'#7a3f66',F);
 m.camper=a.finish(R.gl);m.scale=CK;
 const d1=new MB();wb(d1,-1.03,1.57,-1.3,.05,1.66,.9,col,P,[-1.55,-1.05,1.7,2.2]);d1.box(-1.06,1.5,-1.0,.03,.03,.14,'#999',F);
 wb(d1,-.946,1.57,-1.3,.012,1.62,.86,CREAM,F,[-1.55,-1.05,1.7,2.2]);d1.box(-.936,1.45,-1.02,.02,.03,.12,'#d0d0d0',F);for(const dy of[-1,1])d1.box(-.936,1.95+dy*.2,-1.3,.014,.03,.56,FR,F);for(const dz of[-1,1])d1.box(-.936,1.95,-1.3+dz*.28,.014,.43,.03,FR,F);d1.box(-1.058,1.95,-1.3,.01,.4,.5,W,PN);for(const dy of[-1,1])d1.box(-1.058,1.95+dy*.21,-1.3,.012,.03,.56,'#1b1d20',F);for(const dz of[-1,1])d1.box(-1.058,1.95,-1.3+dz*.29,.012,.45,.03,'#1b1d20',F);m.camperShut=d1.finish(R.gl);
 const d2=new MB();d2.box(-1.5,1.57,-.85,.9,1.66,.05,col,P);d2.box(-1.45,2.5,-1.6,.9,.04,1.7,'#b94a3a',F);for(const zz of[-.78,-2.42])d2.cyl('y',-1.88,1.5,zz,.02,2.0,6,'#999',F,true);m.camperOpen=d2.finish(R.gl);}
const _gcm=getCarModel;getCarModel=function(t,pa,v){const m=_gcm(t,pa,v);if(t==='bus'&&!m.detail)addBusDetail(m);if((t==='truck'||t==='tanker')&&!m.detail)addTruckDetail(m,t);if(t==='van'&&!m.detail)addVanDetail(m);if(t==='caravan'&&!m.camper){addCamper(m,pa);scaleCaravan(m);}return m;};
function caravanInteract(){const p=S.player;if(p.inCar>=0)return;
 if(p.inside>=0){S.prompts.push({btn:'P3',text:'مطبخ وسرير الكرفان'});S.prompts.push({btn:'P2',text:'الخروج من الكرفان'});
  if(IN.e[B.P3])repairMenu(p.inside);
  if(IN.e[B.P2]){CK=ckOf(S.cars[p.inside].type);const c=S.cars[p.inside],cs=Math.cos(c.yaw),sn=Math.sin(c.yaw),lx=-2.0*CK,lz=-1.3*CK;p.x=c.x+lx*cs+lz*sn;p.z=c.z-lx*sn+lz*cs;p.y=groundAt(p.x,p.z);p.inside=-1;}return;}
 const pt=nearestPart(p.x,p.z);if(pt&&pt.k==='door')return;
 for(let i=0;i<S.cars.length;i++){const c=S.cars[i];if(!isCvn(c))continue;CK=ckOf(c.type);const cs=Math.cos(c.yaw),sn=Math.sin(c.yaw),dl=-1.6*CK,dz0=-1.3*CK;
  if(Math.hypot(c.x+dl*cs+dz0*sn-p.x,c.z-dl*sn+dz0*cs-p.z)>3.4)continue;
  const parked=Math.abs(c.speed)<.5;S.prompts.push({btn:'P1',text:'دخول الكرفان'});
  if(IN.e[B.P1]&&parked){c.doorOpen=true;const lx=-.3*CK,lz=-1.25*CK;p.x=c.x+lx*cs+lz*sn;p.z=c.z-lx*sn+lz*cs;p.y=c.y+.74*CK;p.vy=0;p.inside=i;}break;}}
let CK=1.5; // تكبير الكرفان
const isCvn=c=>c.type==='caravan'||c.type==='giantcaravan',ckOf=t=>t==='giantcaravan'?2.2:1.5;
CAR_TYPES.giantcaravan=Object.assign({},CAR_TYPES.caravan,{ar:'كرفان منزلي عملاق'});CAR_COLORS.giantcaravan=['#f2efe6','#d9cfae','#9fb4c8','#c9c3b4'];
if(CAR_TYPES.giantcaravan.st&&CAR_TYPES.giantcaravan.st.price)CAR_TYPES.giantcaravan.st=Object.assign({},CAR_TYPES.caravan.st,{price:CAR_TYPES.caravan.st.price*3});
const GMC={};const _gcm2=getCarModel;
getCarModel=function(t,pa,v){if(t!=='giantcaravan')return _gcm2(t,pa,v);const key=pa+'|'+v;if(GMC[key])return GMC[key];const b=_gcm2('caravan',pa,v),r=2.2/1.5,g=Object.assign({},b);g.dims=Object.assign({},b.dims);for(const n in g.dims)if(typeof g.dims[n]==='number')g.dims[n]*=r;
 for(const n of['eye','doorPos','seatPos','hoodPos','trunkPos','fuelPos','batPos','headPos'])if(b[n])g[n]=b[n].map(x=>x*r);g.scale=2.2;return GMC[key]=g;};
function desertStart(){desertTravel();S.inDesert=true;const p=S.player;const c=makeCar({type:'caravan',paint:'#e8e8e8',x:p.x+9,z:p.z,yaw:S.cars[0].yaw,owned:true,cond:1,fuel:70,engine:1});c.battery=true;c.batCharge=1;c.engineHP=1;c.bodyHP=1;c.y=groundAt(c.x,c.z)+.3;S.cars.push(c);S.spawned[c.id]=1;
 addItem(S.inv,'water',6);addItem(S.inv,'food',6);addItem(S.inv,'jerrycan',2);toast('🏜️ رحلة الصحراء — كرفانك جاهز جنبك. ذئاب وجن بالليل!',8);}
function desertTravel(){const p=S.player,z0=p.z,inDes=-p.z>DESERT_S0&&-p.z<DESERT_S0+DESERT_LEN;const z=inDes?30:-(DESERT_S0+800),x=roadX(z)+(inDes?6:0),dx=x-p.x,dz=z-p.z;
 for(const c of S.cars){if(c===S.cars[p.inCar]||(c.owned&&Math.hypot(c.x-p.x,c.z-z0)<40)){c.x+=dx;c.z+=dz;c.y=groundAt(c.x,c.z)+.3;c.speed=0;for(const k of['vx','vz','vy','wy'])if(c[k]!==undefined)c[k]=0;}}
 p.x=x;p.z=z;p.y=groundAt(x,z);p.inside=-1;toast(inDes?'رجعت للكراج':'🏜️ ماب الصحراء — مفتوحة بالكامل. احذر الذئاب والجن ليلاً',6);}
function camperClamp(wx,wz){let x=wx/CK,z=wz/CK;x=clamp(x,-.66,.31);z=clamp(z,-2.40,-1.05);
 if(x<-.05&&z<-1.5){const dx=x+.05,dz=z+1.5;if(Math.abs(dx)<Math.abs(dz))x=-.05;else z=-1.5;}
 return[x*CK,z*CK];}
const DESERT_WORLD=true; // الغرز والذئاب والجن تعمل فقط داخل عالم الصحراء (غير مفعّل في عالم الطريق)
const DZ={wolves:[],jinn:null,tw:20,tj:50,last:0,mw:null,mj:null};
function wolfMesh(){if(DZ.mw)return DZ.mw;const mb=new MB(),c='#6b6257',d='#4a443c';
 mb.box(0,.62,0,.34,.36,.95,c,MAT.flat);mb.box(0,.72,.62,.26,.26,.3,c,MAT.flat);mb.box(0,.7,.86,.16,.14,.22,d,MAT.flat);mb.box(-.08,.9,.66,.06,.12,.05,d,MAT.flat);mb.box(.08,.9,.66,.06,.12,.05,d,MAT.flat);
 for(const[x,z]of[[-.12,.35],[.12,.35],[-.12,-.35],[.12,-.35]])mb.box(x,.2,z,.08,.42,.09,d,MAT.flat);
 mb.box(0,.62,-.62,.08,.1,.5,d,MAT.flat);mb.box(-.05,.76,.98,.03,.03,.02,'#ffd86b',MAT.emit);mb.box(.05,.76,.98,.03,.03,.02,'#ffd86b',MAT.emit);
 return DZ.mw=mb.finish(R.gl);}
function jinnMesh(){if(DZ.mj)return DZ.mj;const mb=new MB();
 mb.box(0,1.2,0,.55,2.4,.3,'#050505',MAT.flat);mb.box(0,2.6,0,.32,.42,.3,'#050505',MAT.flat);mb.box(-.42,1.6,0,.1,1.5,.1,'#050505',MAT.flat);mb.box(.42,1.6,0,.1,1.5,.1,'#050505',MAT.flat);
 mb.box(-.08,2.64,.16,.07,.04,.02,'#ff2a1a',MAT.emit);mb.box(.08,2.64,.16,.07,.04,.02,'#ff2a1a',MAT.emit);
 return DZ.mj=mb.finish(R.gl);}
function desertTick(){const dt=Math.min(.1,Math.max(0,S.t-DZ.last));DZ.last=S.t;if(S.screen!=='play'||S.paused||dt<=0)return;
 {const p0=S.player;if(p0.inside>=0){const c=S.cars[p0.inside];if(c)CK=ckOf(c.type);if(!c||p0.inCar>=0||Math.abs(c.speed)>1.2)p0.inside=-1;else{const cs=Math.cos(c.yaw),sn=Math.sin(c.yaw),dx=p0.x-c.x,dz=p0.z-c.z;let lx=dx*cs-dz*sn,lz=dx*sn+dz*cs;{const q=camperClamp(lx,lz);lx=q[0];lz=q[1];}p0.x=c.x+lx*cs+lz*sn;p0.z=c.z-lx*sn+lz*cs;p0.y=c.y+.74*CK;p0.vy=0;}}}
 const p=S.player,car=curCar(),inCar=p.inCar>=0&&car,px=inCar?car.x:p.x,pz=inCar?car.z:p.z;
 const des=DESERT_WORLD&&biomeMix(-pz)[1]>.55,hr=S.hour,night=hr>=19.5||hr<5.5;DZ.tw-=dt;DZ.tj-=dt;
 if(des&&DZ.tw<=0&&DZ.wolves.length<3){DZ.tw=18+Math.random()*30;const a=Math.random()*TAU,r=75+Math.random()*30,x=px+Math.sin(a)*r,z=pz+Math.cos(a)*r;if(tileAt(x,z)){DZ.wolves.push({x,z,y:groundAt(x,z),yaw:0,bt:0});sfxTone(90,.6,.12,'sawtooth');toast('🐺 سمعت عواء ذئاب قريب…',3);}}
 for(let i=DZ.wolves.length-1;i>=0;i--){const w=DZ.wolves[i],dx=px-w.x,dz=pz-w.z,d=Math.hypot(dx,dz);if(d>300||(!des&&d>80)){DZ.wolves.splice(i,1);continue;}
  const sp=d>2?(inCar&&Math.abs(car.speed)>12?11:8.5):0;w.yaw+=angDiff(w.yaw,Math.atan2(dx,dz))*Math.min(1,dt*6);w.x+=Math.sin(w.yaw)*sp*dt;w.z+=Math.cos(w.yaw)*sp*dt;w.y=groundAt(w.x,w.z);
  if(d<2.2&&!(p.inside>=0&&!(S.cars[p.inside]||{}).doorOpen)){if(inCar&&Math.abs(car.speed)>6){DZ.wolves.splice(i,1);carDamage(car,3,1);toast('صدمت ذئباً',2);continue;}
   w.bt-=dt;if(w.bt<=0){w.bt=1.4;if(inCar){const k=Math.floor(Math.random()*4);car.tires[k]=Math.max(0,car.tires[k]-.06);car.bodyHP=Math.max(0,car.bodyHP-.02);S.cam.shake=.4;toast('🐺 ذئاب تنهش السيارة! تحرك',2);}else{S.fatigue=Math.min(1,S.fatigue+.08);S.cam.shake=.6;toast('🐺 ذئب عضّك! اهرب للسيارة',2.5);}}}}
 if(!DZ.jinn&&des&&night&&inCar&&DZ.tj<=0){const sd=Math.random()<.5?-1:1;DZ.jinn={x:car.x+Math.sin(car.yaw)*95+Math.cos(car.yaw)*sd*7,z:car.z+Math.cos(car.yaw)*95-Math.sin(car.yaw)*sd*7,t:0,y:0};}
 if(DZ.jinn){const j=DZ.jinn;j.t+=dt;j.y=groundAt(j.x,j.z);const d=Math.hypot(px-j.x,pz-j.z);
  if(d<28||j.t>30||!des||!night){if(d<28){sfxTone(55,1.4,.25,'sawtooth');setTimeout(()=>sfxTone(233,.6,.07,'square'),300);S.cam.shake=1;toast(['…ارجع…','ما كان لازم تجي هنا','وراك…','كنا ننتظرك'][Math.floor(Math.random()*4)],3.5);}DZ.jinn=null;DZ.tj=70+Math.random()*90;}}}
function drawWolves(){for(const w of DZ.wolves){M4.trs(_SM,w.x,w.y,w.z,w.yaw,0,0,1);R.draw(wolfMesh(),_SM);}
 if(DZ.jinn){const j=DZ.jinn,yw=Math.atan2(S.player.x-j.x,S.player.z-j.z);M4.trs(_SM,j.x,j.y,j.z,yw,0,0,1);R.draw(jinnMesh(),_SM);}}
function drawAnimals(){desertTick();drawWolves();for(const a of FUN.an){M4.trs(_SM,a.x,a.y+(a.alive?Math.abs(Math.sin(S.t*3+a.x))*.06:.7),a.z,a.yaw,0,a.alive?0:PI/2,1);R.draw(camelMesh(),_SM);}}
function genJobs(){const s=-S.player.z,k0=Math.floor(s/BLK),out=[],names={village:'القرية',city:'المدينة',gas:'محطة الوقود',dealer:'معرض السيارات',oasis:'الواحة',farm:'المزرعة',cabins:'الكبائن',abhouse:'البيوت المهجورة'};
 const T=[{name:'توصيل طرد',rate:130,l:1.35},{name:'بضاعة هشة',rate:200,l:1.5,frag:1},{name:'نقل مسافر',rate:165,l:1.3,pass:1}];const cand=[];
 for(let k=k0+1;k<=k0+16;k++){const b=blockInfo(k);if(names[b.kind]&&b.sc-s>1200&&b.sc-s<9000)cand.push([b,b.sc-s]);}
 for(let i=0;i<3&&cand.length;i++){const q=cand.splice(Math.floor(Math.random()*cand.length),1)[0],t=T[i%3],dist=q[1];out.push({name:t.name,dn:names[q[0].kind],x:roadX(-q[0].sc),z:-q[0].sc,dist,reward:Math.max(200,Math.round(dist/1000*t.rate)),t:Math.round(dist/15*t.l+60),frag:t.frag||0,pass:t.pass||0});}return out;}
function jobEntries(L){if(S.job){L.push({t:'الطلب الحالي: '+S.job.name+' ← '+S.job.dn,sub:'المكافأة '+AR(S.job.reward)+' ريال',en:false,fn:()=>{}});L.push({t:'إلغاء الطلب الحالي',en:true,fn:()=>{S.job=null;toast('أُلغي الطلب');closeMenu();}});return;}
 const kk=Math.floor(-S.player.z/BLK);if(!S.jobOffers||S.jobOffers.k!==kk)S.jobOffers={k:kk,list:genJobs()};
 if(!S.jobOffers.list.length)L.push({t:'لا توجد طلبات حالياً',en:false,fn:()=>{}});
 for(const j of S.jobOffers.list)L.push({t:'📦 '+j.name+' إلى '+j.dn,sub:AR((j.dist/1000).toFixed(1))+' كم — '+AR(j.reward)+' ريال — '+AR(Math.round(j.t/60))+' دقيقة',en:true,fn:()=>{S.job=Object.assign({},j,{t0:j.t,hp0:(curCar()||{bodyHP:1}).bodyHP});toast('بدأ الطلب: '+j.name+' ← '+j.dn+' — تابع السهم الأخضر',5);closeMenu();}});}
function jobTick(dt,inCar,car){const j=S.job;if(!j)return;j.t-=dt;const p=inCar?car:S.player,d=Math.hypot(p.x-j.x,p.z-j.z);
 if(j.t<=0){toast('انتهى الوقت — فشل الطلب',5);S.job=null;return;}
 if(inCar&&d<50&&Math.abs(car.speed)<3.5){let r=j.reward,msg='✔ وصل الطلب! +'+AR(r)+' ريال';if(j.frag&&car.bodyHP<j.hp0-.08){r=Math.round(r*.4);msg='وصلت البضاعة متضررة: +'+AR(r)+' ريال';}else if(j.t>j.t0*.5){r=Math.round(r*1.15);msg='✔ وصلت بسرعة! +'+AR(r)+' ريال';}S.money+=r;toast(msg,5);S.job=null;savePersist();}}
function drawJobHUD(){const j=S.job;if(!j||S.screen!=='play')return;const car=curCar(),inCar=S.player.inCar>=0&&car,p=inCar?car:S.player,d=Math.hypot(p.x-j.x,p.z-j.z);
 const ang=Math.atan2(CAMV.tx-CAMV.x,CAMV.tz-CAMV.z),tg=Math.atan2(j.x-p.x,j.z-p.z);let rel=tg-ang;while(rel>PI)rel-=TAU;while(rel<-PI)rel+=TAU;
 const tm=Math.max(0,Math.ceil(j.t)),mm=Math.floor(tm/60),ss=tm%60;ctx.save();rrect(20,152,300,86,14,'rgba(8,12,18,.6)');
 txt('📦 '+j.name+' ← '+j.dn,310,170,17,'#ffe08a','right','700');txt(AR((d/1000).toFixed(1))+' كم  ·  '+AR(mm)+':'+AR(String(ss).padStart(2,'0'))+'  ·  '+AR(j.reward)+' ريال',310,196,15,'#fff','right','600');
 txt(d<80?'قف عند الوجهة لتسليم الطلب':'اتبع الطريق للأمام',310,220,13,'#aab6c2','right','500');
 ctx.translate(48,196);ctx.rotate(-rel);ctx.fillStyle='#5bd6a0';ctx.beginPath();ctx.moveTo(0,-20);ctx.lineTo(15,6);ctx.lineTo(5,6);ctx.lineTo(5,18);ctx.lineTo(-5,18);ctx.lineTo(-5,6);ctx.lineTo(-15,6);ctx.closePath();ctx.fill();ctx.restore();}
function dealerHint(p){const s=-p.z;for(let k=Math.floor((s-100)/BLK);k<=Math.floor((s+400)/BLK);k++){if(k<0)continue;const b=blockInfo(k);if(b.kind!=='dealer'||(FUN.dh&&FUN.dh[k]))continue;const d=b.sc-s;if(d>0&&d<350){(FUN.dh=FUN.dh||{})[k]=1;toast('🚗 معرض السيارات قدامك بعد '+AR(Math.round(d))+' م',6);}}}
function funUpdate(dt,inCar,car){dealerHint(inCar?car:S.player);jobTick(dt,inCar,car);
 radioKeys(inCar,dt);
 const p=S.player;nearTilesWide(p.x,p.z,t=>{if(!t.smokers)return;for(const sm of t.smokers){if(Math.hypot(sm.x-p.x,sm.z-p.z)>170)continue;
  if(Math.random()<dt*10)emit(sm.x+(Math.random()-.5),sm.y,sm.z+(Math.random()-.5),(Math.random()-.5)*.5,1.4+Math.random(),(Math.random()-.5)*.5,4+Math.random()*2,1.1,.2,.2,.21,.55,3.5);
  if(sm.fire&&Math.random()<dt*18)emit(sm.x+(Math.random()-.5)*.3,sm.y-.3,sm.z+(Math.random()-.5)*.3,0,1.6,0,.5,.45,1,.5,.1,.9,-.4);}});
 // جمال تعبر الطريق
 if(inCar&&Math.abs(car.speed)>8){FUN.t-=dt;if(FUN.t<=0&&FUN.an.length<2){FUN.t=35+Math.random()*55;const fz=Math.cos(car.yaw)<0?-1:1,zA=car.z+fz*190,xr=roadX(zA);
  if(tileAt(xr,zA)&&flatK(-zA)<.6){const sd=Math.random()<.5?-1:1;FUN.an.push({x:xr+sd*(roadHW(zA)+14),z:zA,y:groundAt(xr,zA),yaw:-sd*PI/2,dir:-sd,alive:true,sp:1.8,xr});}}}
 for(let i=FUN.an.length-1;i>=0;i--){const a=FUN.an[i],d=Math.hypot(a.x-p.x,a.z-p.z);
  if(d>420){FUN.an.splice(i,1);continue;}
  if(a.alive){if(inCar&&IN.b[B.S1]&&d<70)a.sp=7;a.xr=roadX(a.z);a.x+=a.dir*a.sp*dt;a.y=groundAt(a.x,a.z);
   if(Math.abs(a.x-a.xr)>roadHW(a.z)+16&&Math.sign(a.x-a.xr)===a.dir){FUN.an.splice(i,1);continue;}
   if(inCar&&d<150&&d>90&&S.t-FUN.warn>6){FUN.warn=S.t;toast('⚠ جمل يعبر الطريق قدامك!',3);sfxTone(880,.12,.12,'square');setTimeout(()=>sfxTone(880,.12,.12,'square'),200);}
   if(inCar&&d<2.6&&Math.abs(car.speed)>1.5){const v=Math.abs(car.speed);carDamage(car,Math.min(26,v*1.2+5),1);car.speed*=.35;car.vx*=.35;car.vz*=.35;a.alive=false;toast('💥 صدمت جملاً! السيارة تضررت',4);S.cam.shake=1;}}}
}
function funAudio(dt){if(!AU.ready||S.paused||S.screen!=='play')return;const car=curCar(),inCar=S.player.inCar>=0&&car;const sp=inCar?Math.abs(car.speed):S.player.speed;
 if(!(inCar&&car.engineOn&&FUN.radio&&FUN.st===3))libStop();
 if(inCar&&car.engineOn&&FUN.radio){FUN.bt-=dt;if(FUN.bt<=0){FUN.bt=.4;const n=FUN.note++,ch=[110,98,87.3,98][Math.floor(n/8)%4],pen=[1,1.19,1.33,1.5,1.78,2];
  if(n%4===0){sfxTone(ch,.7,.05,'triangle');}
  if(Math.random()<.8)sfxTone(ch*4*pen[Math.floor(Math.random()*6)],.32,.022,'sine');if(n%2===0)sfxNoise(.05,6000,.01,'highpass');}}
 FUN.amb-=dt;if(FUN.amb<=0&&S.W.rain<.1&&sp<22){if(isNight()){FUN.amb=.13;sfxTone(4300+Math.random()*150,.045,.011,'sine');}else{FUN.amb=1.2+Math.random()*3;const f=2000+Math.random()*1800;sfxTone(f,.07,.02,'sine');setTimeout(()=>sfxTone(f*1.25,.07,.018,'sine'),110);}}
 if(inCar&&S.t-FUN.wh>1.1){for(const c of S.traffic){if(Math.hypot(c.x-car.x,c.z-car.z)<13&&Math.abs(car.speed)+Math.abs(c.speed)>14){FUN.wh=S.t;sfxNoise(.7,900,.2,'bandpass');break;}}}}
/* ================= v3: مسارات + محركات + فيزياء + مرور + صوت ================= */
const ENG_TS0={4:180,6:220,8:285,10:340,12:390,16:520},ENG_CC0={4:1600,6:3500,8:5700,10:5200,12:6500,16:8000},ENG_SPL={4:66,6:78,8:70,10:88,12:80,16:76},ENG_TM=[1,1.18,1.35,1.49],ENG_PM=[1,1.55,1.95,2.3];
const ENGD={none:{n:'بدون محرك',m:0}};
(function(){const nm=v=>typeof AR==='function'?AR(v):String(v);
 const defs=[['stock','4 سلندر',4,1600,0],['i4s','4 سلندر صغير',4,1000,0],['i4b','4 سلندر',4,2500,0],['i4t','4 سلندر تيربو',4,2000,1],
 ['v6s','V6',6,2500,0],['v6','V6',6,3500,0],['turbo','6 سلندر تيربو',6,3000,1],['v6b','V6 سعة كبيرة',6,4200,0],
 ['v8s','V8',8,4000,0],['v8','V8',8,5700,0],['v8t','V8 تيربو',8,6200,1],['v8b','V8 سعة كبيرة',8,7000,0],
 ['v10','V10',10,5200,0],['v10b','V10',10,5700,0],['race','V10 سباق تيربو',10,5000,3],
 ['v12s','V12',12,5500,0],['v12','V12',12,6500,0],['v12b','V12 سعة كبيرة',12,7500,0],['v12t','V12 تيربو',12,6000,1],
 ['v16s','V16',16,7000,0],['v16','V16',16,8000,0],['v16b','V16 سعة كبيرة',16,9000,0],['w16','W16 رباعي التيربو',16,8000,2]];
 for(const[k,lab,cyl,cc,tb]of defs){const hp=Math.round(cc/1000*ENG_SPL[cyl]*ENG_PM[tb]),sp=ENG_TS0[cyl]*Math.pow(cc/ENG_CC0[cyl],.3)*ENG_TM[tb]/180,kmh=Math.round(sp*180/5)*5;
  ENGD[k]={n:lab+' · '+nm(cc)+' سي سي · '+nm(hp)+' حصان · حتى '+nm(kmh)+' كم/س',m:hp/106,sp:sp,cyl:cyl,cc:cc,hp:hp,turbo:tb?1:0,rare:cyl>=10?1:0,snd:cyl>=10||tb>=2?'sport':cyl===8?'v8':cyl===6?'v6':(tb?'sport':undefined)};
  if(!ENGD[k].snd)delete ENGD[k].snd;}})();
ITEMS.turbo_kit={n:'طقم تيربو',price:900,color:'#c0392b'};
for(const k in ENGD)if(k!=='none')ITEMS['eng_'+k]={n:ENGD[k].n,price:Math.round(300*ENGD[k].m*ENGD[k].m),color:'#6b7a8a'};
function qPush(k,v){const q=(S.partQ=S.partQ||{});(q[k]=q[k]||[]).push(v);}
function qPop(k,def){const q=(S.partQ=S.partQ||{}),a=q[k];if(!a||!a.length)return def;
 const tot=(S.inv[k]||0)+S.cars.reduce((n,c)=>n+((c.storage&&c.storage[k])||0),0);
 while(a.length>Math.max(tot,1)){let mi=0;for(let i=1;i<a.length;i++)if(a[i]<a[mi])mi=i;a.splice(mi,1);}
 let bi=0;for(let i=1;i<a.length;i++)if(a[i]>a[bi])bi=i;return a.splice(bi,1)[0];}
function pickEngine(type,r){const x=r();if(x<.003)return'w16';if(x<.007)return'v16b';if(x<.012)return'v16';if(x<.016)return'v16s';if(x<.02)return'race';if(x<.026)return'v12t';if(x<.032)return'v12b';if(x<.04)return'v12';if(x<.047)return'v12s';if(x<.055)return'v10b';if(x<.065)return'v10';if(x<.08)return'v8b';if(x<.1)return'v8t';if(x<.125)return'turbo';if(x<.2)return'v8';if(x<.26)return'v8s';if(x<.31)return'v6b';if(x<.38)return'v6';if(x<.44)return'v6s';if(x<.5)return'none';if(x<.55)return'i4t';if(x<.6)return'i4b';if(x<.64)return'i4s';return'stock';}
function narrowK(s){let m=0;const k0=Math.floor(s/BLK);for(let k=k0-1;k<=k0+1;k++){if(k<0)continue;const b=blockInfo(k);if(b.kind==='none')continue;const r=b.kind==='tunnel'?b.hl:b.hl*.4+15;m=Math.max(m,1-sstep(r,r+35,Math.abs(s-b.sc)));}return Math.max(m,1-sstep(100,300,s+30));}
function cruiseK(s){if(s<1800)return 0;const pos=(s-1800)%7000;return sstep(0,300,pos)*(1-sstep(3300,3600,pos));}
function laneNf(s){if(s<=0)return 1;const SG=2400,k=Math.floor(s/SG),f=s/SG-k;const NL=q=>[3,3,2,3,3,2,3,2][hash2(q,31,SEED)%8];
 const ck=cruiseK(s);return 1+(Math.max(lerp(NL(k),NL(k+1),sstep(.9,1,f)),2+ck)-1)*(1-narrowK(s))*(1-biomeMix(s)[3]*(1-ck));}
function roadHW(z){return 4.5+(laneNf(-z)-1)*3.6;}
// ---------- فيزياء السيارة: نموذج دراجة ديناميكي + انتقال الوزن + تعليق ----------
function stepCar(c,dt,inp){
 const m=carModel(c),dm=m.dims,st=c.st,E=(()=>{const e0=ENGD[c.eng||'stock']||ENGD.stock;return c.turboKit?Object.assign({},e0,{m:e0.m*(1+.25*Math.min(+c.turboKit||1,40)),sp:(e0.sp!==undefined?e0.sp:Math.pow(e0.m||1,.55))*Math.pow(1+.25*Math.min(+c.turboKit||1,40),.55),turbo:1}):e0;})();if(c.eng==='none')c.engineOn=false;
 const a_=Math.max(.8,dm.frontZ),b_=Math.max(.8,-dm.rearZ),WB=a_+b_,mass=st.mass,W=mass*9.81,Iz=mass*a_*b_*1.35+mass*.4;
 let flats=0;for(const t of c.tires)if(t<=.02)flats++;const tireAvg=(c.tires[0]+c.tires[1]+c.tires[2]+c.tires[3])/4;
 const mu=clamp(1.35*surfaceGrip(c)*st.grip*(.55+.45*tireAvg)*(1-flats*.15),.5,1.85);
 const dOff_=Math.abs(c.x-roadX(c.z))>roadHW(c.z)+SHOULDER,sandy=(DESERT_WORLD&&dOff_)?clamp((biomeMix(-c.z)[1]-.45)/.4,0,1):0,on=c.engineOn&&c.fuel>0&&c.eng!=='none',power=on?(.28+.72*c.engineHP):0;
 const maxv=Math.min(205,50*Math.max(.6,Math.min(1.3,1+.45*(st.max/52-1)))*(E.sp!==undefined?E.sp:Math.pow(E.m||1,.55))*(.55+.45*c.engineHP)*(1-flats*.12)),accC=st.acc*Math.min(E.m||1,7);c._maxv=maxv;
 const clutch=c.clutchHP===undefined?1:clamp(c.clutchHP,0,1),shk=c.shockHP===undefined?1:clamp(c.shockHP,0,1),thr=(()=>{const tt=clamp(inp.throttle||0,0,1);let s=c.thrS||0;s+=(tt-s)*Math.min(1,dt*(tt>s?3.6:8));if(tt===0&&s<.03)s=0;c.thrS=s;return s;})(),brk=inp.brake||0,hand=!!inp.hand,awd=(c.type==='suv'||c.type==='pickup'||c.type==='super');
 const sp0=Math.abs(c.vx*Math.sin(c.yaw)+c.vz*Math.cos(c.yaw));
 const maxSteer=.62/(1+Math.pow(sp0/13,1.35));c.steerIn+=(clamp(inp.steer||0,-1,1)-c.steerIn)*Math.min(1,dt*(sp0>1?7:11));
 c.brkP=(c.brkP||0)+(brk-(c.brkP||0))*Math.min(1,dt*(brk>(c.brkP||0)?5:9));const brkE=c.brkP;const dl=-c.steerIn*maxSteer;c.steer=dl;c.steerVis=-c.steerIn*(.5-.18*Math.min(1,sp0/30));
 const n=Math.max(1,Math.ceil(dt/.01)),h=dt/n;let vF=0,vL=0,r=c.yawRate,ax=c.ax||0,spinSlip=0,lockR=false,lockF=false;
 for(let k=0;k<n;k++){
  const fx=Math.sin(c.yaw),fz=Math.cos(c.yaw),lx=Math.cos(c.yaw),lz=-Math.sin(c.yaw);vF=c.vx*fx+c.vz*fz;vL=c.vx*lx+c.vz*lz;
  const sg=vF>=0?1:-1,sp=Math.abs(vF),dN=clamp(mass*ax*.55/WB,-W*.25,W*.25),Nf=W*b_/WB-dN,Nr=W*a_/WB+dN;
  let drive=0,brake=0;
  if(on&&thr>0){const f=1-Math.pow(clamp(vF/maxv,0,1),2.4);const gW=Math.max(8,st.max)/5,vp=Math.max(vF,0),gg=Math.min(4,Math.floor(vp/gW)),gr=clamp((vp-gg*gW)/gW,0,1),gtq=gg===0?.95+.12*gr:(.82+.28*(1-gr))*(gr<.08?.5+gr/.08*.5:1);drive=mass*accC*power*thr*f*gtq*(vF<-.3?2.2:1)*(1-.5*Math.min(1,c.sink||0));}
  if(brk>0||brkE>.02){if(vF>.8)brake=Math.min(mass*st.br,mass*8.6)*brkE;else if(on){const f=1-Math.pow(clamp(-vF/(maxv*.25),0,1),2);drive-=mass*accC*.6*power*brk*f;}else brake=mass*st.br*brk*.5*sg;}
  const fh=hand?mass*st.br*.9:0;
  const absK=.98-.55*Math.min(1,Math.abs(dl)/.1)*Math.min(1,sp/6),Fbf=Math.min(brake*.72,mu*Nf*absK)*(sp>.3?1:0),Fbr=Math.min(Math.min(brake*.28,mu*Nr*.6*(absK/.98))+fh,mu*Nr)*(sp>.3?1:0); // ABS يترك جزءاً من الاحتكاك للتوجيهlockR=hand&&sp>3;
  const cap0=mu*Nr*(awd?1.25:1)*(drive<0?1.3:1),cap=cap0*1.0;const Fdr=clamp(drive,-cap,cap);spinSlip=Math.max(spinSlip,Math.max(0,Math.abs(drive)-cap0)/mass);
  const Fxf=-Fbf*sg,Fxr=Fdr-Fbr*sg;
  const coast=(thr>0||brk>0)?0:mass*Math.min(sp/h*.5,on?.9:.5)*sg;
  const Fres=-(mass*(.012+.04*sandy)*9.81*Math.min(1,sp/.5)*sg+mass*(c.sink||0)*3.4*Math.min(1,sp/.4)*sg+.00055*mass*vF*Math.abs(vF)+coast)-mass*9.81*Math.sin(c.pitch)*.95;
  const vs=Math.max(sp,.6),al_f=Math.atan2(vL+a_*r,vs)-dl*sg,al_r=Math.atan2(vL-b_*r,vs);
  const Mf=Math.sqrt(Math.max(0,(mu*Nf)**2-Fxf*Fxf)),Mr=Math.sqrt(Math.max(0,(mu*Nr*(awd?1.25:1))**2-(Fxr*.5)**2))*(lockR?.38:1.1);
  const Fyf=-Mf*Math.sin(1.25*Math.atan(6.5*al_f)),Fyr=-Mr*Math.sin(1.25*Math.atan(6.5*al_r));
  const cd=Math.cos(dl),sd=Math.sin(dl);
  ax=(Fxf*cd-Fyf*sd+Fxr+Fres)/mass;const ay=(Fyf*cd+Fxf*sd+Fyr)/mass;c.ay=ay;
  vF+=(ax+r*vL)*h;vL+=(ay-r*vF)*h;r+=(a_*(Fyf*cd+Fxf*sd)-b_*Fyr)/Iz*h;
  const w=1-sstep(1.2,4.5,sp);if(w>0){const rk=vF/WB*Math.tan(dl);r+=(rk-r)*Math.min(1,w*h*18);vL*=1-w*Math.min(1,h*14);}
  if(brk>0&&thr<=0&&Math.abs(vF)<.25&&(!on||vF>=0)&&!(on&&brk>0&&vF<.8&&drive<0)){vF*=.5;}
  r-=r*h*(.4+.7*Math.min(1,sp/25)+(hand?0:.6*Math.min(1,Math.abs(vL)/4)));c.yaw+=r*h;const nfx=Math.sin(c.yaw),nfz=Math.cos(c.yaw),nlx=Math.cos(c.yaw),nlz=-Math.sin(c.yaw);c.vx=vF*nfx+vL*nlx;c.vz=vF*nfz+vL*nlz;}
 c.yawRate=r;c.ax=ax;const vF2=c.vx*Math.sin(c.yaw)+c.vz*Math.cos(c.yaw);c.speed=vF2;c.slip=Math.max(Math.abs(vL),Math.min(12,spinSlip*1.4));
 lockF=brk>.9&&Math.abs(vF2)>3&&mu<.5;
 // عجلات: الأمامية تتبع الأرض، الخلفية قد تنزلق أو تنقفل
 c.spin+=(lockF?0:vF2/dm.wr)*dt;c.spinR+=(lockR?0:(vF2+Math.sign(vF2||1)*Math.min(18,spinSlip*2.2))/dm.wr)*dt;
 // تصادم مع الثابت
 let px=c.x+c.vx*dt,pz=c.z+c.vz*dt;const hwR=dm.W*.46;let impact=0,inx=0,inz=0;
 for(const off of[dm.L*.33,0,-dm.L*.33]){const cxp=px+off*Math.sin(c.yaw),czp=pz+off*Math.cos(c.yaw);const rr_=pushCircle(cxp,czp,hwR,c.y,_pc);
  if(rr_.hit){px+=rr_.x-cxp;pz+=rr_.z-czp;const l=Math.hypot(rr_.nx,rr_.nz)||1;inx=rr_.nx/l;inz=rr_.nz/l;const vn=c.vx*inx+c.vz*inz;if(vn<0){impact=Math.max(impact,-vn);c.vx-=1.28*vn*inx;c.vz-=1.28*vn*inz;c.vx*=.94;c.vz*=.94;}}}
 if(impact>1.2)carDamage(c,impact,off0(c,inx,inz));c.x=px;c.z=pz;
 // ارتفاع + ميلان + نوابض ومساعدات صدمات
 const hw=dm.hw*.8,f=cw(c,0,dm.frontZ),rr=cw(c,0,dm.rearZ),lf=cw(c,hw,0),rt=cw(c,-hw,0);
 const yF=groundAt(f[0],f[1]),yR=groundAt(rr[0],rr[1]),yL=groundAt(lf[0],lf[1]),yRt=groundAt(rt[0],rt[1]);
 const tp=Math.atan2(yF-yR,Math.max(1,dm.frontZ-dm.rearZ)),tr=Math.atan2(yL-yRt,hw*2),ty=(yF+yR)/2;
 {const gv=(ty-(c.pty===undefined?ty:c.pty))/Math.max(dt,.001);c.pty=ty;c.gvy=(c.gvy||0)*.8+gv*.2;
  if(!c.air&&!c.tum&&(c.y-ty)>1.3&&c.gvy<-3&&Math.abs(vF2)>14){c.air=1;c.vy=Math.max(0,c.gvy);c.airT=0;c.rv=clamp(-r*vF2*.03,-2.4,2.4)+(Math.random()-.5)*.5;c.pv=clamp((tp-c.pitch)*1.2,-.8,.8);}
  if(c.air){c.vy-=9.8*dt;c.y+=c.vy*dt;c.airT+=dt;c.roll+=c.rv*dt;c.pitch+=c.pv*dt;c.pitch=clamp(c.pitch,-1.2,1.2);
   if(c.y<=ty&&c.vy<=0){const imp=-c.vy;c.y=ty;c.air=0;let a=c.roll-Math.round(c.roll/TAU)*TAU;c.roll=a;
    if((Math.abs(a)>1&&imp>3)||(imp>13&&Math.abs(a)>.45)||imp>22){c.tum=1;c.rv=(a>=0?1:-1)*Math.min(7,2.5+imp*.25);carDamage(c,Math.min(30,imp*1.2),0);cm_shake();c.vx*=.6;c.vz*=.6;if(c===curCar())toast('💥 انقلبت السيارة!',2.4);}
    else{if(imp>9)carDamage(c,imp*.5,0);if(imp>8)cm_shake();c.shockHP=Math.max(0,shk-imp*.012);}}}
  else if(c.tum){c.roll+=c.rv*dt;c.rv*=Math.exp(-dt*1.3);c.vx*=1-dt*.9;c.vz*=1-dt*.9;c.y+=(ty-c.y)*Math.min(1,dt*16);if(Math.abs(c.rv)<.6){c.tum=0;c.roll=c.roll-Math.round(c.roll/TAU)*TAU;}}
  else{c.y+=(ty-c.y)*Math.min(1,dt*(c.y-ty>.5?30:16));c.pitch+=(tp-c.pitch)*Math.min(1,dt*12);c.roll+=(tr-c.roll)*Math.min(1,dt*(Math.abs(c.roll-tr)>.5?3:12));}}
 const heavy=mass>4500,zeta=(st.sus||(c.type==='sport'||c.type==='super'?.72:(heavy?.4:.55)))*(.6+.4*shk)*1.25,wn=heavy?7:10.5;
 const wk=1+.8*(1-shk),rg=(c.type==='sport'||c.type==='super'?.045:(heavy?.1:.075))*wk,tgtP=clamp(ax/9.81*.035*wk,-.07,.07),tgtR=clamp((c.ay||0)/9.81*rg,-.14,.14); // ميلان = تسارع ÷ g × صلابة النابض
 c.leanV+=(wn*wn*(tgtP-c.lean)-2*zeta*wn*c.leanV)*dt;c.lean+=c.leanV*dt;c.lean2V+=(wn*wn*(tgtR-c.lean2)-2*zeta*wn*c.lean2V)*dt;c.lean2+=c.lean2V*dt;
 const offr=Math.abs(c.x-roadX(c.z))>roadHW(c.z)+SHOULDER,rough=offr?.09:.014,gn=(vnoise(c.z*.8+c.x*.3,1.7,SEED)-.5)*rough*2*Math.min(1,Math.abs(vF2)/10);
 c.hv+=(wn*wn*1.6*(gn-c.h)-2*zeta*wn*1.3*c.hv)*dt;c.h+=c.hv*dt;c.bump=c.h;
 const relP=c.lean,relR=c.lean2,tpT=Math.tan(tp),trT=Math.tan(tr);
 let wsum=0;for(let i=0;i<m.wheels.length;i++){const w=m.wheels[i],wp=cw(c,w.x,w.z),yw=groundAt(wp[0],wp[1]);const dev=yw-(ty+w.z*tpT+w.x*trT);
  const tgt=clamp(dev-(relP*w.z+relR*w.x),-.22,.22);
  if(!c.sv)c.sv=[0,0,0,0];let xx=c.susp[i]||0,vv=c.sv[i]||0;const wnw=19,zw=.2+.6*shk,cwd=2*zw*wnw,ns=Math.max(1,Math.ceil(dt/.006)),hh=dt/ns;
  for(let q=0;q<ns;q++){vv+=(wnw*wnw*(tgt-xx)-cwd*vv)*hh;xx+=vv*hh;} // نابض + مساعد صدمة لكل عجلة: x''=k(هدف-x)-c·x'
  c.susp[i]=clamp(xx,-.24,.24);c.sv[i]=vv;wsum+=vv;}
 c.hv+=clamp(wsum/Math.max(1,m.wheels.length),-6,6)*.35*dt*wn;
 {const spd=Math.abs(vF2);let sk=c.sink||0;
 if(sandy>0){const soft=(awd?.65:1)*(mass>3500?1.4:1);c._sandT=spd<9?Math.min(12,(c._sandT||0)+dt):Math.max(0,(c._sandT||0)-dt*2);const gr=clamp(((c._sandT||0)-4)/5,0,1);sk+=dt*gr*((thr>.3&&spd<8?.16:0)*soft*sandy+(spd<1.2&&thr>.4?.12*soft*sandy:0))-dt*(spd>12?.5:spd>6?.15:0);if(sk>.35&&sk<.4&&c===curCar()&&S.t-(c._sw||-99)>40){c._sw=S.t;toast('الرمل ناعم هنا — حافظ على السرعة ولا تقف',4);}}else{sk-=dt*.5;c._sandT=Math.max(0,(c._sandT||0)-dt*3);}
 if(sk>.6&&spd<1.5&&hand&&(S.inv.tools||0)>0){sk-=dt*.28;if(S.t-(c._dg||0)>6){c._dg=S.t;if(c===curCar())toast('⛏ تحفر حول الإطارات…',2);}}
 c.sink=clamp(sk,0,1);if(c.sink>.85&&c===curCar()&&S.t-(c._stk||-99)>25){c._stk=S.t;toast('🏜 غرزت في الرمل! اضغط فرامل اليد للحفر (تحتاج أدوات) أو جرّب تروّح بهدوء',5);}}
 c.vis={pitch:c.pitch+c.lean,roll:c.roll+c.lean2,y:c.y+c.h-(c.sink||0)*.14};c.rpm=Math.abs(vF2);
 {const user=(c===curCar())||c.owned;if(user&&on){const spd=Math.abs(vF2),eM=E.m||1,ld=.18+.82*thr*(spd<maxv*.97?1:.45),wr=1+.35*(1-c.engineHP);
  // استهلاك الوقود يزيد مع قوة المحرك والحمل والخمول وتآكل المحرك
  const lps=(st.cons/100)*.0088*(spd*(.45+.9*ld)+2.4+3*thr)*Math.pow(eM,.9)*wr*(E.turbo?1+.35*thr*thr:1);
  c.fuel=Math.max(0,c.fuel-lps*dt);
  if(c.fuel<st.fuel*.12&&c===curCar()&&S.t-(c._lowF||-99)>45){c._lowF=S.t;toast('⛽ الوقود منخفض — ابحث عن محطة',3.5);}
  if(thr>.7&&spd<7)c.clutchHP=Math.max(0,clutch-dt*.0035*thr*accC/6);
  if(hand&&thr>.4&&spd>3)c.clutchHP=Math.max(0,(c.clutchHP===undefined?clutch:c.clutchHP)-dt*.01);
  if(c.doorOpen&&spd>5){c.doorOpen=false;if(c===curCar())toast('أُغلق باب الكرفان تلقائياً مع السرعة',2.5);}
  if(offr&&spd>8)c.shockHP=Math.max(0,(c.shockHP===undefined?shk:c.shockHP)-dt*.0009*spd/20);}}
 c.hood+=(c.hoodT-c.hood)*Math.min(1,dt*4);c.door+=(c.doorT-c.door)*Math.min(1,dt*5);c.trunk+=(c.trunkT-c.trunk)*Math.min(1,dt*4);return impact;}
// ---------- صوت المحرك ----------
function o1(E,T,c,thr,vol){const sp=Math.abs(c.speed),E0=ENGD[c.eng||'stock']||ENGD.stock,key=E0.snd||c.st.eng,TT=ENG[key]||T;
 const mx=c.st.max*Math.pow(E0.m||1,.55),G=[0,.17,.3,.46,.64,.82,1.02],fr=sp/mx;let g=c._g||0;while(g<5&&fr>G[g+1]*.97)g++;while(g>0&&fr<G[g]*.8)g--;
 if(g!==c._g){c._sh=.28;c._g=g;}c._sh=Math.max(0,(c._sh||0)-.016);const rn=clamp((fr-G[g])/(G[g+1]-G[g]),0,1),idle=c.engineOn?1:0;
 let rpm=c.starting?.2:0;if(idle){rpm=.16+.84*(g===0?Math.min(1,.2+rn*.95+thr*.4):(.34+.62*rn));rpm+=thr*.06;if(c._sh>0)rpm-=.14*Math.min(1,c._sh*5);}rpm=clamp(rpm,0,1);
 const f=TT.f0*(1+rpm*(TT.f1/TT.f0-1)*.9)*(1+(idle&&rpm<.25?.02*Math.sin(S.t*(11+TT.n)):0)),a=AU.ctx.currentTime;
 if(E.type!==key){E.o1.setPeriodicWave(AU.waves[key]||AU.waves.v4);E.type=key;}const load=c._sh>0?0:thr;
 E.o1.frequency.setTargetAtTime(f,a,.03);E.o2.frequency.setTargetAtTime(f*.5,a,.03);E.o3.frequency.setTargetAtTime(f*2.01,a,.03);
 E.lp.frequency.setTargetAtTime(380+rpm*2100+load*900,a,.04);E.g.gain.setTargetAtTime((idle||c.starting)?vol*(.07+load*.09+rpm*.05):0,a,.05);
 E.ng.gain.setTargetAtTime(idle?vol*(.01+load*.04*rpm):0,a,.05);E.nf.frequency.setTargetAtTime(500+rpm*2500,a,.05);
 E.tg.gain.setTargetAtTime((E0.turbo||c.turboKit)&&idle?vol*clamp(load*rpm*1.2,0,1)*.012:0,a,.08);E.tb.frequency.setTargetAtTime(2400+rpm*4200,a,.08);
 if(idle&&thr<.05&&c._pthr>.6&&rpm>.55&&vol>.4&&Math.random()<.7)sfxNoise(.12,600,.22*vol,'lowpass');c._pthr=thr;}
// ---------- الراديو: محطات وصوت ----------
const MYTRACKS=[];/* ضع هنا الأغاني: {n:'الاسم',d:'data:audio/mpeg;base64,...'} */
const STN=['إذاعة الصحراء','إذاعة الهدوء','إذاعة الإيقاع','أغانيّ'],RVOL=[.5,1,1.7];
function libStop(){const l=FUN.lib;if(l&&l.src){try{l.src.onended=null;l.src.stop();}catch(e){}}FUN.lib=null;}

function libPlay(){if(!MYTRACKS.length||(FUN.lib&&FUN.lib.busy))return;const t=MYTRACKS[(FUN.li=(FUN.li||0)+1)%MYTRACKS.length];FUN.lib={busy:1};
 fetch(t.d).then(r=>r.arrayBuffer()).then(b=>AU.ctx.decodeAudioData(b)).then(buf=>{const src=AU.ctx.createBufferSource(),g=AU.ctx.createGain();g.gain.value=[.4,.7,1][FUN.vol];src.buffer=buf;src.connect(g);g.connect(AU.master);src.start();FUN.lib={src,g};src.onended=()=>{if(FUN.lib&&FUN.lib.src===src)FUN.lib=null;};toast('🎵 '+t.n,3);}).catch(()=>{FUN.lib=null;});}
function radioKeys(inCar,dt){return;if(!inCar||S.menu||S.work||S.anim)return;
 if(IN.e[B.U]){FUN.radio=!FUN.radio;toast(FUN.radio?'📻 '+STN[FUN.st]:'📻 الراديو مغلق',1.8);}
 if(FUN.radio&&(IN.e[B.R]||IN.e[B.L])){{const NS=MYTRACKS.length?4:3;FUN.st=(FUN.st+(IN.e[B.R]?1:NS-1))%NS;FUN.note=0;libStop();}toast('📻 '+STN[FUN.st],1.8);}
 if(IN.e[B.D]){FUN.vol=(FUN.vol+1)%3;toast('🔊 مستوى الصوت '+['منخفض','متوسط','عالٍ'][FUN.vol],1.4);}}
function funAudio(dt){if(!AU.ready||S.paused||S.screen!=='play')return;const car=curCar(),inCar=S.player.inCar>=0&&car;const sp=inCar?Math.abs(car.speed):S.player.speed;
 if(inCar&&car.engineOn&&FUN.radio){FUN.bt-=dt;const V=RVOL[FUN.vol],st=FUN.st;const bl=[.6,.75,.5][st];
  if(st===3){if(!FUN.lib)libPlay();}else if(FUN.bt<=0){FUN.bt=bl;const n=FUN.note++;
   if(st===0){const sc=[0,1,4,5,7,8,10,12],root=146.8;FUN.mi=clamp((FUN.mi===undefined?3:FUN.mi)+Math.floor(Math.random()*5)-2,0,7);const fq=root*Math.pow(2,sc[FUN.mi]/12)*2;
    sfxTone(fq,.55,.03*V,'triangle');if(Math.random()<.35)setTimeout(()=>sfxTone(fq*1.5,.4,.016*V,'triangle'),bl*500);if(n%8===0)sfxTone(root/2,2.4,.05*V,'sine');
    if(n%8===0||n%8===3||n%8===5)sfxTone(95,.14,.09*V,'sine');else sfxNoise(.04,3500,.03*V,'highpass');}
   else if(st===1){const ch=[[220,261.6,329.6],[174.6,220,261.6],[196,246.9,293.7],[164.8,196,246.9]][Math.floor(n/8)%4];
    if(n%8===0)for(const f of ch)sfxTone(f,3.6,.03*V,'sine');sfxTone(ch[n%3]*2,1.1,.02*V,'sine');}
   else{const bs=[55,55,65.4,49][Math.floor(n/8)%4];if(n%2===0)sfxTone(62,.16,.12*V,'sine');else sfxNoise(.05,5500,.035*V,'highpass');
    if(n%4===0||n%4===3)sfxTone(bs,.3,.05*V,'sawtooth');if(n%4===1)sfxTone(bs*4*[1,1.2,1.5,1.78][Math.floor(Math.random()*4)],.18,.018*V,'square');}}}
 FUN.amb-=dt;if(FUN.amb<=0&&S.W.rain<.1&&sp<22){if(isNight()){FUN.amb=.13;sfxTone(4300+Math.random()*150,.045,.011,'sine');}else{FUN.amb=1.2+Math.random()*3;const f=2000+Math.random()*1800;sfxTone(f,.07,.02,'sine');setTimeout(()=>sfxTone(f*1.25,.07,.018,'sine'),110);}}
 if(inCar){if(S.t-FUN.wh>1.1){for(const c of S.traffic){if(Math.hypot(c.x-car.x,c.z-car.z)<13&&Math.abs(car.speed)+Math.abs(c.speed)>14){FUN.wh=S.t;sfxNoise(.7,900,.2,'bandpass');break;}}}
  if(Math.abs(car.hv||0)>.9&&S.t-(FUN._th||0)>.3){FUN._th=S.t;sfxNoise(.14,220,.16,'lowpass');}}}
// ---------- قائمة الورشة: سحب وتركيب المحرك ----------
function repairMenu(i){const c=S.cars[i];c.hoodT=1;
 openMenu({type:'repair',title:'ورشة السيارة — '+c.T.ar+' — '+(ENGD[c.eng||'stock']||ENGD.stock).n,car:i,
  info:()=>[['المحرك',c.eng==='none'?0:c.engineHP],['البطارية',c.battery?c.batCharge:0],['الوقود',c.fuel/c.st.fuel],['الهيكل',c.bodyHP],['المساعدات',c.shockHP]].concat(c.tires.map((t,k)=>['إطار '+['أمامي أيسر','أمامي أيمن','خلفي أيسر','خلفي أيمن'][k],t])),
  build:()=>{const inv=S.inv,L=[];
    if(isCvn(c)){CK=ckOf(c.type);const parked=Math.abs(c.speed)<.5,sit=parked&&!c.engineOn;
     L.push({t:c.doorOpen?'🚪 إغلاق باب الكرفان':'🚪 فتح باب الكرفان',sub:c.doorOpen?'الباب مفتوح — الذئاب تقدر تقرب':'الباب مغلق',en:parked,fn:()=>{c.doorOpen=!c.doorOpen;toast(c.doorOpen?'فتحت الباب':'أغلقت الباب');}});
     L.push({t:'🍳 طبخ على الفرن',sub:'وجبة مطبوخة تشبع أكثر (يحتاج طعام ٠.٥ لتر وقود غاز) — طعام '+(inv.food||0),en:sit&&inv.food>0&&c.fuel>1&&S.hunger>.1,fn:()=>startWork('جارٍ الطبخ على الفرن…',4,()=>{addItem(inv,'food',-1);c.fuel=Math.max(0,c.fuel-.5);S.hunger=Math.max(0,S.hunger-.85);toast('أكلت وجبة مطبوخة — شبعت');})});
     L.push({t:'☕ شاي في المطبخ',sub:'يروي العطش ويرفع النشاط — ماء '+(inv.water||0),en:sit&&inv.water>0&&c.fuel>1,fn:()=>startWork('جارٍ تحضير الشاي…',3,()=>{addItem(inv,'water',-1);c.fuel=Math.max(0,c.fuel-.2);S.thirst=Math.max(0,S.thirst-.4);S.fatigue=Math.max(0,S.fatigue-.08);toast('شربت شاي — أحسن');})});
     L.push({t:'🛏 قيلولة ٣ ساعات',sub:'تنقص التعب وتمر الساعات',en:sit&&S.fatigue>.1,fn:()=>startWork('جارٍ النوم…',3,()=>{S.hour+=3;if(S.hour>=24){S.hour-=24;S.day++;}S.fatigue=Math.max(0,S.fatigue-.4);S.hunger=Math.min(1,S.hunger+.06);S.thirst=Math.min(1,S.thirst+.06);toast('نمت قيلولة');})});
     L.push({t:'🛌 النوم في السرير للصباح',sub:'يرتاح كلياً ويبدأ يوم جديد (الباب لازم يكون مغلقاً)',en:sit&&!c.doorOpen,fn:()=>startWork('جارٍ النوم في السرير…',5,()=>{if(S.hour>=19.3)S.day++;S.hour=6.15;S.fatigue=0;S.hunger=Math.min(1,S.hunger+.14);S.thirst=Math.min(1,S.thirst+.14);toast('استيقظت صباحاً — أنت مرتاح',3.5);})});}
    L.push({t:c.battery?'إزالة البطارية':'تركيب البطارية',sub:c.battery?'ستعود للحقيبة':'تتطلب بطارية في الحقيبة ('+(inv.battery||0)+')',en:c.battery||inv.battery>0,
    fn:()=>startWork(c.battery?'جارٍ إزالة البطارية…':'جارٍ تركيب البطارية…',1.8,()=>{if(c.battery){qPush('battery',c.batCharge);c.battery=false;c.engineOn=false;addItem(inv,'battery',1);toast('تمت إزالة البطارية');}else{c.battery=true;c.batCharge=qPop('battery',.3+Math.random()*.6);addItem(inv,'battery',-1);toast('تم تركيب البطارية ✔');}})});
   L.push({t:'تعبئة وقود من الجالون',sub:'جالون وقود ١٠ لتر ('+(inv.jerrycan||0)+')',en:inv.jerrycan>0&&c.fuel<c.st.fuel-1,fn:()=>startWork('جارٍ التعبئة…',2,()=>{const add=Math.min(10,c.st.fuel-c.fuel);c.fuel+=add;addItem(inv,'jerrycan',-1);toast('أُضيف '+AR(Math.round(add))+' لتر');})});
   const worst=c.tires.indexOf(Math.min(...c.tires));
   L.push({t:'تغيير الإطار الأسوأ',sub:'يتطلب إطاراً + أدوات (إطار '+(inv.tire||0)+' / أدوات '+(inv.tools||0)+')',en:inv.tire>0&&inv.tools>0&&c.tires[worst]<.95,fn:()=>startWork('جارٍ تغيير الإطار…',2.4,()=>{c.tires[worst]=1;addItem(inv,'tire',-1);toast('تم تغيير الإطار ✔');})});
   L.push({t:'إصلاح المحرك',sub:'يتطلب قطع غيار + أدوات (قطع '+(inv.parts||0)+')',en:inv.parts>0&&inv.tools>0&&c.eng!=='none'&&c.engineHP<.98,fn:()=>startWork('جارٍ إصلاح المحرك…',3,()=>{c.engineHP=Math.min(1,c.engineHP+.45);addItem(inv,'parts',-1);toast('تحسّنت حالة المحرك ✔');})});
       L.push({t:'إصلاح الهيكل (سمكرة)',sub:'يتطلب قطع غيار + أدوات (قطع '+(inv.parts||0)+')',en:inv.parts>0&&inv.tools>0&&c.bodyHP<.98,fn:()=>startWork('جارٍ إصلاح الهيكل…',3.5,()=>{c.bodyHP=Math.min(1,c.bodyHP+.5);addItem(inv,'parts',-1);toast('تم إصلاح الهيكل ✔');})});
    if((inv.turbo_kit||0)>0||c.turboKit){const why=c.eng==='none'?'لا يوجد محرك':inv.tools>0?'':'تحتاج أدوات';
     L.push({t:'تركيب تيربو'+(c.turboKit?' (مركّب '+AR(c.turboKit)+')':''),sub:why||'يتراكم: كل طقم يرفع القوة ~٢٥٪',en:!why&&inv.turbo_kit>0,fn:()=>startWork('جارٍ تركيب التيربو…',3,()=>{const n=inv.turbo_kit||0;if(n<=0)return;c.turboKit=(+c.turboKit||0)+n;addItem(inv,'turbo_kit',-n);toast('تم تركيب '+AR(n)+' تيربو ✔',4);})});}
    L.push({t:'تغيير المساعدات (ممتصات الصدمات)',sub:'يتطلب قطع غيار + أدوات (قطع '+(inv.parts||0)+')',en:inv.parts>0&&inv.tools>0&&c.shockHP<.98,fn:()=>startWork('جارٍ تغيير المساعدات…',3,()=>{c.shockHP=Math.min(1,c.shockHP+.6);addItem(inv,'parts',-1);toast('تم تغيير المساعدات ✔');})});
if(c.eng!=='none')L.push({t:'سحب المحرك ('+(ENGD[c.eng]||ENGD.stock).n+')',sub:'يتطلب صندوق أدوات — يذهب للحقيبة (يمكنك السحب من أي سيارة)',en:inv.tools>0&&!c.engineOn&&Math.abs(c.speed)<.5,
    fn:()=>startWork('جارٍ سحب المحرك…',5,()=>{qPush('eng_'+c.eng,c.engineHP);addItem(inv,'eng_'+c.eng,1);c.eng='none';c.engineOn=false;toast('سُحب المحرك — السيارة بدون محرك');})});
   for(const k of Object.keys(inv).filter(k=>k.startsWith('eng_')))L.push({t:'تركيب: '+ITEMS[k].n,sub:c.eng==='none'?'السيارة بدون محرك':'يُستبدل المحرك الحالي ويعود للحقيبة',en:inv.tools>0&&!c.engineOn,
    fn:()=>startWork('جارٍ تركيب المحرك…',6,()=>{const nk=k.slice(4);const oldE=c.eng,oldH=c.engineHP,hpN=qPop(k,.25+Math.random()*.55);if(oldE!=='none'){qPush('eng_'+oldE,oldH);addItem(inv,'eng_'+oldE,1);}addItem(inv,k,-1);c.eng=nk;c.engineHP=hpN;toast('تم التركيب: '+ENGD[nk].n+' ✔'+(ENGD[nk].rare?' محرك نادر!':''),4);})});
   L.push({t:'فتح الصندوق وإدارة الأغراض',sub:'نقل الأغراض بين الحقيبة والسيارة',en:true,fn:()=>{closeMenuKeep();trunkMenu(i);}});L.push({t:'إغلاق',en:true,fn:()=>closeMenu()});return L;},
  onClose:()=>{c.hoodT=0;}});}
// ---------- مرور ذكي متعدد المسارات ----------
function cm_shake(){S.cam.shake=Math.max(S.cam.shake||0,1.2);}
function sigPush(){S.sigL=(S.sigL||[]).filter(t=>S.t-t<2.6);S.sigL.push(S.t);}
function hornBeep(vol){try{const a=AU.ctx;if(!a||!AU.master)return;const o1=a.createOscillator(),o2=a.createOscillator(),g=a.createGain();o1.type=o2.type='square';o1.frequency.value=392;o2.frequency.value=494;
 g.gain.setValueAtTime(0,a.currentTime);g.gain.linearRampToValueAtTime(vol,a.currentTime+.03);g.gain.setValueAtTime(vol,a.currentTime+.32);g.gain.linearRampToValueAtTime(0,a.currentTime+.4);
 o1.connect(g);o2.connect(g);g.connect(AU.master);o1.start();o2.start();o1.stop(a.currentTime+.45);o2.stop(a.currentTime+.45);}catch(e){}}

function clearInner(c,lane,tgt,lw){for(const o of[curCar(),...S.traffic]){if(!o||o===c)continue;const f=(-(o.z-c.z))*lane,lat=(o.x-roadX(o.z))*lane;if(Math.abs(lat-tgt)<lw*.6&&f>-18&&f<48)return false;}return true;}
function updateTraffic(dt){
 const p=S.player,car=curCar(),ref=(p.inCar>=0&&car)?car:p;const s0=-ref.z;const T=S.traffic;
 const city=(()=>{const k=Math.max(0,Math.floor(s0/BLK));const b=blockInfo(k);return b.kind==='city'&&Math.abs(s0-b.sc)<b.hl+200;})();
 const target=Math.round((city?10:8)*S.quality)+(S.W.rain>.5?-2:0);S.spawnT=(S.spawnT||0)-dt;
 if(T.length<target&&S.spawnT<=0&&s0>40){S.spawnT=1.6;const dir=Math.random()<.55?1:-1,behind=Math.random()<.3,ds=(behind?-1:1)*(behind?260:340)*(.85+Math.random()*.4),sp=s0+ds;
  if(sp>20){const z=-sp,lane=dir>0?1:-1,nl=Math.max(1,Math.round(laneNf(sp))),lw=roadHW(z)/nl,li=Math.floor(Math.random()*nl),x=roadX(z)+lane*(li+.5)*lw;
   const ok=tileAt(x,z)&&!T.some(o=>Math.hypot(o.x-x,o.z-z)<40)&&!S.cars.some(o=>Math.hypot(o.x-x,o.z-z)<12);
   if(ok){const type=pickTrafficType(),tt=CAR_TYPES[type];const c=makeCar({type,paint:pick(Math.random,CAR_COLORS[type]),x,z,yaw:roadHeading(z)+(dir>0?0:PI),cond:.85,fuel:80});
    const er=Math.random();c.eng=er<.12?'v8':er<.35?'v6':'stock';
    c.engineOn=true;c.owned=false;c.batCharge=1;const reckless=Math.random()<.14&&tt.kind==='pass'&&type!=='van';
    const base=tt.st.max*Math.pow(ENGD[c.eng].m,.55)*(.4+Math.random()*.22)*(city?.55:1);
    const tr=Math.random();c.ai={dir,off:lane*(li+.5)*lw,li,speed:reckless?Math.min(tt.st.max*.9,base*1.6):base,over:false,overT:0,seed:Math.random()*10,weave:reckless?.7:0,reck:reckless,idleT:0,temper:tr<.25?'stubborn':tr<.5?'yield':tr<.78?'timid':'angry'};
    c.speed=c.ai.speed*.8;c.vx=Math.sin(c.yaw)*c.speed;c.vz=Math.cos(c.yaw)*c.speed;T.push(c);}}}
 for(let i=T.length-1;i>=0;i--){const c=T[i],d=Math.hypot(c.x-ref.x,c.z-ref.z);if((closedAt(-c.z)||closedAt(-c.z+30)||closedAt(-c.z-30))&&d>110){T.splice(i,1);continue;}if(d>650||!tileAt(c.x,c.z)){if(d>200||!tileAt(c.x,c.z)){T.splice(i,1);continue;}}
  const inp=trafficInput(c,dt);stepCar(c,dt,inp);if(c.bodyHP<.05||c.engineHP<.02)c.engineOn=false;
  if(Math.random()<dt*.02&&c.ai.reck&&S.W.wet>.2){c.yawRate+=(Math.random()-.5)*1.6;}}
 for(let i=0;i<T.length;i++){const a=T[i];if(car&&Math.hypot(a.x-car.x,a.z-car.z)<14)carVsCar(a,car);
  for(let j=i+1;j<T.length;j++)if(Math.hypot(a.x-T[j].x,a.z-T[j].z)<14)carVsCar(a,T[j]);
  for(const o of S.cars)if(o!==car&&Math.hypot(a.x-o.x,a.z-o.z)<14)carVsCar(a,o);}}
function trafficInput(c,dt){const a=c.ai,dir=a.dir,lane=dir>0?1:-1;const fx=Math.sin(c.yaw),fz=Math.cos(c.yaw),lx=Math.cos(c.yaw),lz=-Math.sin(c.yaw);
 const nlN=Math.max(1,Math.round(laneNf(-c.z))),lwN=roadHW(c.z)/nlN,liN=Math.min(a.li,nlN-1);
 let want=lane*(liN+.5)*lwN;if(a.over)want=(nlN>1&&liN>0)?lane*(liN-.5)*lwN:-lane*lwN*.5;if(a.yd>0){a.yd-=dt;a.over=false;want=(liN<nlN-1)?lane*(liN+1.5)*lwN:lane*(nlN*lwN-1.1);if(a.panic&&liN>=nlN-1)want=lane*(nlN*lwN-.35);}else a.panic=0;a.off+=(want-a.off)*Math.min(1,dt*(a.yd>0&&a.panic?2.4:a.yd>0?1.6:.9));
 const look=clamp(9+Math.abs(c.speed)*.9,12,42),zt=c.z-dir*look,tx=roadX(zt)+a.off+(a.weave?Math.sin(S.t*.9+a.seed)*a.weave:0);
 const err=angDiff(c.yaw,Math.atan2(tx-c.x,zt-c.z));let steer=-clamp(err*2.6,-1,1);
 let vd=a.speed*(1-.22*S.W.rain)*(1-.45*S.W.fog)*(1-.3*S.W.sand),blocked=null,gapMin=1e9;
 const others=[];const pc=curCar();if(pc&&S.player.inCar>=0)others.push(pc);for(const o of S.cars)if(Math.hypot(o.x-c.x,o.z-c.z)<80)others.push(o);for(const o of S.traffic)if(o!==c&&Math.hypot(o.x-c.x,o.z-c.z)<80)others.push(o);
 for(const o of others){const dx=o.x-c.x,dz=o.z-c.z,f=dx*fx+dz*fz,l=Math.abs(dx*lx+dz*lz),sz=(carModel(o).dims.W+carModel(c).dims.W)/2+.5;if(f>0&&f<55&&l<sz+.7&&f<gapMin){gapMin=f;blocked=o;}}
 if(blocked){const os=blocked.vx*fx+blocked.vz*fz,oncoming=os<-2;
  const can=(nlN>1&&liN>0)?clearInner(c,lane,(liN-.5)*lwN,lwN):clearOpp(c,lane);
  if(!oncoming&&!a.over&&os<a.speed-3&&gapMin<42&&can){a.over=true;a.overT=7;}
  if(a.over&&gapMin<7&&oncoming===false){vd=Math.min(vd,os);}else if(!a.over||oncoming){vd=Math.min(vd,Math.max(0,os-(gapMin<14?5:0)));if(gapMin<10)vd=0;}}
 if(a.over){a.overT-=dt;if(!blocked||a.overT<=0){if(a.overT<=-1||!blocked)a.over=false;}}
 // الطريق المغلق: تتوقف البوتات قبل الحاجز
 {const fz=Math.cos(c.yaw);let dc=-1;for(let q=10;q<=100;q+=10){if(closedAt(-(c.z+fz*q))){dc=q;break;}}if(dc>0&&!closedAt(-c.z))vd=Math.min(vd,Math.max(0,(dc-16)*.45));}
 // ردّة فعل البوتات على البوري والفلاش
 let forceBrake=0,drift=false;
 {const pr=(S.sigL||[]).filter(t=>S.t-t<2.6).length,pc2=curCar();
  if(pc2&&S.player.inCar>=0&&(pr>=2||(IN.b[B.S1]&&!S.menu))){const dx=pc2.x-c.x,dz=pc2.z-c.z,f=dx*fx+dz*fz,l=Math.abs(dx*lx+dz*lz);
   const ps=pc2.vx*fx+pc2.vz*fz,rel=ps-c.speed,tim=a.temper==='timid';if(f<-2&&f>(tim?-55:-32)&&l<(tim?4.5:3)&&ps>-2&&(!tim||rel>5||ps>24)&&(!a.rt||S.t-a.rt>7)){a.rt=S.t;a.hb=0;}}
  if(a.rt&&S.t-a.rt<4.5){const tt=S.t-a.rt;
   if(a.temper==='yield'){const ok2=(liN<nlN-1)?clearInner(c,lane,(liN+1.5)*lwN,lwN):true;if(ok2&&!(a.yd>0))a.yd=4.5;a.over=false;vd=Math.min(vd,a.speed*.92);}
    else if(a.temper==='timid'){if(!(a.yd>0))a.yd=6;a.panic=1;a.over=false;vd=Math.min(vd,a.speed*(tt<2.2?.45:.7));if(tt<1.2)forceBrake=.35;}
   else if(a.temper==='angry'){a.over=false;if(!a.hb&&tt>.2){a.hb=1;const d=Math.hypot(c.x-S.cam.x,c.z-S.cam.z);hornBeep(Math.max(.02,.16-d*.004));}
    if(tt<1.5)forceBrake=.9;else vd=Math.min(vd,a.speed*.4);}
   else{a.over=false;}}}
 if(a.reck){a.dt=(a.dt||0)-dt;if(a.dt<-4.5){a.dt=1.5+Math.random()*1.2;}if(a.dt>0){drift=true;steer=Math.sin(S.t*3.1+a.seed)*.95;}}
 const vF=c.speed,e=vd-vF;if(forceBrake)return{throttle:0,brake:forceBrake,steer,hand:false};
 if(drift)return{throttle:1,brake:0,steer,hand:true};
 return{throttle:e>0?clamp(e*.45,0,1):0,brake:e<0?clamp(-e*.35,0,1):0,steer,hand:false};}

/* ================= الحلقة الرئيسية ================= */
let _last=0,_boot=0;
function bootStep(){ // تهيئة تدريجية
 if(_boot===0){if(!R.init(1280,720)){LOBBY.fail=true;return;}FARRING=buildFarRing();WLD.onTile=onTileBuilt;_boot=1;}
 else if(_boot===1){streamUpdate(GARAGE.cx+10,GARAGE.cz,false);let have=0;const cx=-1,cz=0;for(let a=-2;a<=2;a++)for(let b=-2;b<=2;b++)if(WLD.tiles.has(tkey(cx+a,cz+b)))have++;_boot=1;LOBBY.loadP=have/25;
  if(have>=25||(WLD.tiles.has(tkey(-1,0))&&have>=12&&S.t>25)){const ks=Object.keys(CAR_TYPES);LOBBY.k=0;_boot=2;}}
 else if(_boot===2){const ks=Object.keys(CAR_TYPES);const k=ks[LOBBY.k++];if(k)getCarModel(k,CAR_COLORS[k][0]);if(LOBBY.k>=ks.length){_boot=3;}}
 else if(_boot===3){applyQuality();S.screen='lobby';}}
function updatePlay(dt){
 const p=S.player;const car=curCar();const inCar=p.inCar>=0&&car;
 updateTime(dt);ENVC=computeEnv(S.W,ENVC);
 const frozen=!!(S.menu||S.work||S.anim||S.sleeping);
 updateInteract(dt);updateSleep(dt);
 for(let i=S.msgs.length-1;i>=0;i--){S.msgs[i].t-=dt;if(S.msgs[i].t<=0)S.msgs.splice(i,1);}
 // التحكم بالسيارة
 const noPad=IN.n===0;
 if(inCar){let thr=0,brk=0,steer=0,hand=false;
  if(!frozen&&!noPad){thr=IN.v[B.B2];brk=IN.v[B.B1];steer=IN.ax[0];hand=IN.b[B.P3];
   if(S.micro>0){steer=steer*.15+Math.sin(S.t*2.2)*.25;thr*=.6;}
   if(S.fatigue>.7&&S.fatigue<=.88&&S.micro<=0)steer*=.96;}
  else{brk=.6;}
  {const cr=cruiseCtl(car,thr,brk,hand);thr=cr[0];brk=cr[1];}
  stepCar(car,dt,{throttle:thr,brake:brk,steer,hand});
  p.x=car.x;p.z=car.z;p.y=car.y;p.yaw=car.yaw;p.speed=Math.abs(car.speed);carEffects(car,dt,true);
 }else{stepPlayer(dt,!frozen&&!noPad&&S.screen==='play');}
 // سيارات أخرى
 for(let i=0;i<S.cars.length;i++){const c=S.cars[i];if(i===S.cur&&inCar)continue;if(c._p2){if(inCar&&Math.abs(c.x-car.x)<12&&Math.abs(c.z-car.z)<12)carVsCar(car,c);continue;}
  const sp2=c.vx*c.vx+c.vz*c.vz;if(sp2>.01||c.hood>.01||c.door>.01||c.trunk>.01||!c.vis){if(sp2>.01||!c.vis){stepCar(c,dt,{brake:1,hand:true});if(!c.vis){c.vx=c.vz=0;}}else{c.hood+=(c.hoodT-c.hood)*Math.min(1,dt*4);c.door+=(c.doorT-c.door)*Math.min(1,dt*5);c.trunk+=(c.trunkT-c.trunk)*Math.min(1,dt*4);}}
  else{c.hood+=(c.hoodT-c.hood)*Math.min(1,dt*4);c.door+=(c.doorT-c.door)*Math.min(1,dt*5);c.trunk+=(c.trunkT-c.trunk)*Math.min(1,dt*4);}
  if(inCar&&Math.abs(c.x-car.x)<12&&Math.abs(c.z-car.z)<12)carVsCar(car,c);}
 if(inCar)for(let i=0;i<S.cars.length;i++){}
 SPL.update(dt,p,inCar?car:null);updateTraffic(dt);for(const c of S.traffic)carEffects(c,dt,false);updateNpcs(dt);updateSurvival(dt);updateObjective();
 funUpdate(dt,inCar,car);updateParticles(dt);streamUpdate(SPL.mx(inCar?car.x:p.x,'x'),SPL.mx(inCar?car.z:p.z,'z'),false);
 S.dist=Math.max(S.dist,-p.z);updateCamera(dt);
 S.autosave-=dt;if(S.autosave<=0){S.autosave=25;savePersist();}}
let _slowT=0,_fpsA=.016;
function frame(ts){requestAnimationFrame(frame);if(LOBBY.eco&&S.screen!=='boot'&&_last&&ts-_last<29)return;let dt=(ts-_last)/1000;_last=ts;if(!(dt>0))dt=.016;dt=Math.min(dt,.05);S.t+=dt;SPL.regs=SPL.info();pollInput(dt);
 if(S.screen==='play'&&!S.paused){_fpsA+=(dt-_fpsA)*.05;const lim=LOBBY.eco?.045:.028;if(_fpsA>lim&&LOBBY.q>0){_slowT+=dt;if(_slowT>4){_slowT=0;LOBBY.q--;applyQuality();_fpsA=.016;toast('خُفّضت جودة الرسوم تلقائياً لتخفيف الحرارة',4);}}else _slowT=Math.max(0,_slowT-dt);}
 try{
 if(S.screen==='boot'){bootStep();ctx.fillStyle='#0b1018';ctx.fillRect(0,0,1280,720);ctx.font='900 70px Arial,sans-serif';ctx.fillStyle='#fff';ctx.textAlign='center';ctx.direction='ltr';ctx.textBaseline='middle';ctx.fillText('MILE ZERO',640,270);
  txt(LOBBY.fail?'المتصفح لا يدعم WebGL':'جارٍ التحميل…',640,350,24,'#ffd166','center','700');bar(390,390,500,14,_boot/3*.4+LOBBY.loadP*.6,'#4f86f7');return;}
 ENVC=computeEnv(S.W,ENVC);
 if(S.screen==='lobby'){S.W.time+=dt;streamUpdate(-30,22,false);lobbyInput();drawLobby(dt);}
 else if(S.screen==='loading'){loadingStep(dt);}
 else if(S.screen==='play'){
  if(!S.paused){updatePlay(dt);}
  if(SPL.regs)renderSplit();else{renderScene(ENVC,CAMV);ctx.drawImage(R.cv,0,0,1280,720);vignette();drawWorldLabels();drawDetourHUD();drawJobHUD();drawHUD();drawEnding();drawCollapse();}updateAudio(dt);funAudio(dt);}
 }catch(e){console.error(e);window.__lastErr=e&&e.stack||String(e);ctx.fillStyle='rgba(0,0,0,.8)';ctx.fillRect(0,0,1280,60);ctx.fillStyle='#f66';ctx.font='14px monospace';ctx.textAlign='left';ctx.direction='ltr';ctx.fillText(String(e&&e.message||e).slice(0,140),10,30);}}
window.addEventListener('gigenlite-pause',()=>{S.paused=true;try{if(window.GigenLite&&GigenLite.stopVibrate)GigenLite.stopVibrate();}catch(e){}if(AU.ctx)AU.ctx.suspend&&AU.ctx.suspend();savePersist();});
window.addEventListener('gigenlite-resume',()=>{S.paused=false;if(AU.ctx)AU.ctx.resume&&AU.ctx.resume();});
window.__MZ={S,IN,R,WLD,B,STREAM};
requestAnimationFrame(frame);

