// Rolling-ball simulator: rigid steel spheres against exact triangle meshes. Penalty contact, Coulomb friction, rolling resistance.
// balls geo.bin balls.txt out.bin T tiltx tilty mu crr e [dt]
#include <bits/stdc++.h>
using namespace std; typedef double D;
struct V{D x,y,z; V operator+(V o)const{return{x+o.x,y+o.y,z+o.z};} V operator-(V o)const{return{x-o.x,y-o.y,z-o.z};} V operator*(D s)const{return{x*s,y*s,z*s};} D dot(V o)const{return x*o.x+y*o.y+z*o.z;} V X(V o)const{return{y*o.z-z*o.y,z*o.x-x*o.z,x*o.y-y*o.x};} D n()const{return sqrt(dot(*this));}};
const D R=4,PI_=M_PI; D MASS=.00785*4/3*M_PI*64, IB=.4*MASS*16;
struct T3{V a,b,c;};
V closest(V p,const T3&t){V ab=t.b-t.a,ac=t.c-t.a,ap=p-t.a;D d1=ab.dot(ap),d2=ac.dot(ap);if(d1<=0&&d2<=0)return t.a;V bp=p-t.b;D d3=ab.dot(bp),d4=ac.dot(bp);if(d3>=0&&d4<=d3)return t.b;D vc=d1*d4-d3*d2;if(vc<=0&&d1>=0&&d3<=0)return t.a+ab*(d1/(d1-d3));V cp=p-t.c;D d5=ab.dot(cp),d6=ac.dot(cp);if(d6>=0&&d5<=d6)return t.c;D vb=d5*d2-d1*d6;if(vb<=0&&d2>=0&&d6<=0)return t.a+ac*(d2/(d2-d6));D va=d3*d6-d5*d4;if(va<=0&&(d4-d3)>=0&&(d5-d6)>=0)return t.b+(t.c-t.b)*((d4-d3)/((d4-d3)+(d5-d6)));D k=1/(va+vb+vc);return t.a+ab*(vb*k)+ac*(vc*k);}
struct Body{int ty;D p[16];vector<T3>t;V lo,hi;D cs=4;int nx,ny,nz;vector<vector<int>>g; D th=0,om=0,tq=0; V rot0,ax; D w=0,ang=0,s=0,sv=0;D fmax=0;
 void build(){lo={1e9,1e9,1e9};hi={-1e9,-1e9,-1e9};for(auto&q:t)for(V v:{q.a,q.b,q.c}){lo={min(lo.x,v.x),min(lo.y,v.y),min(lo.z,v.z)};hi={max(hi.x,v.x),max(hi.y,v.y),max(hi.z,v.z)};}
  nx=(hi.x-lo.x)/cs+1;ny=(hi.y-lo.y)/cs+1;nz=(hi.z-lo.z)/cs+1;g.resize((size_t)nx*ny*nz);
  for(int i=0;i<(int)t.size();i++){auto&q=t[i];auto r=[&](D a,D b,D c,D l){return pair<int,int>((min({a,b,c})-l)/cs,(max({a,b,c})-l)/cs);};auto X=r(q.a.x,q.b.x,q.c.x,lo.x),Y=r(q.a.y,q.b.y,q.c.y,lo.y),Z=r(q.a.z,q.b.z,q.c.z,lo.z);
   for(int x=X.first;x<=X.second;x++)for(int y=Y.first;y<=Y.second;y++)for(int z=Z.first;z<=Z.second;z++){if((X.second-X.first)*(Y.second-Y.first+1)*(Z.second-Z.first+1)>8){V c{lo.x+(x+.5)*cs,lo.y+(y+.5)*cs,lo.z+(z+.5)*cs};if((closest(c,q)-c).n()>cs*.88)continue;}g[((size_t)x*ny+y)*nz+z].push_back(i);}}}
 void near(V c,D r,vector<int>&o){o.clear();if(c.x+r<lo.x||c.y+r<lo.y||c.z+r<lo.z||c.x-r>hi.x||c.y-r>hi.y||c.z-r>hi.z)return;int a=max(0,(int)((c.x-r-lo.x)/cs)),b=min(nx-1,(int)((c.x+r-lo.x)/cs)),d=max(0,(int)((c.y-r-lo.y)/cs)),e=min(ny-1,(int)((c.y+r-lo.y)/cs)),f=max(0,(int)((c.z-r-lo.z)/cs)),h=min(nz-1,(int)((c.z+r-lo.z)/cs));
  for(int x=a;x<=b;x++)for(int y=d;y<=e;y++)for(int z=f;z<=h;z++)for(int i:g[((size_t)x*ny+y)*nz+z])if((closest(c,t[i])-c).n()<r)o.push_back(i);sort(o.begin(),o.end());o.erase(unique(o.begin(),o.end()),o.end());}
 V rotv(V v,D a)const{D c=cos(a),s_=sin(a);return v*c+ax.X(v)*s_+ax*(ax.dot(v)*(1-c));}
 V tol(V v)const{if(ty==0)return v;if(ty==2)return v-ax*s;return rotv(v-rot0,-ang)+rot0;}
 V tow(V v)const{return ty==0||ty==2?v:rotv(v,ang);} // directions
 V vel(V q)const{if(ty==0)return{0,0,0};if(ty==2)return ax*sv;return (ax*w).X(q-rot0);}
};
struct Gear{int N;vector<array<D,2>>v; // one tooth period of the outline, angle folded, sampled finely, counter-clockwise
 D pit,hs; void rd(FILE*f){int n;if(fread(&n,4,1,f)!=1)exit(1);v.resize(n);if(fread(v.data(),16,n,f)!=(size_t)n)exit(1);}
 bool hit(D x,D y,D&d,D&nx,D&ny)const{D r=hypot(x,y);if(r>31.05||r<28)return false;D a=atan2(y,x),k=floor(a/pit+.5)*pit,c=cos(k),s=sin(k),X=x*c+y*s,Y=-x*s+y*c;D b=1e9;bool in=false;
  for(size_t i=0;i+1<v.size();i++){D ax=v[i][0],ay=v[i][1],ux=v[i+1][0]-ax,uy=v[i+1][1]-ay,L=ux*ux+uy*uy,t=max(0.,min(1.,((X-ax)*ux+(Y-ay)*uy)/L)),qx=ax+ux*t-X,qy=ay+uy*t-Y,q=qx*qx+qy*qy;if(q<b){b=q;D l=sqrt(L);nx=uy/l;ny=-ux/l;in=(X-ax)*nx+(Y-ay)*ny<0;}}
  if(!in)return false;d=sqrt(b);D n0=nx*c-ny*s;ny=nx*s+ny*c;nx=n0;return true;}
}GA,GB;
struct Ball{V p,v,w;int col;D t0;bool on=true;vector<vector<int>>c;vector<V>cp;};
int main(int n,char**a){FILE*f=fopen(a[1],"rb");vector<Body>B;while(1){int h[2];if(fread(h,4,2,f)!=2)break;Body b;b.ty=h[0];fread(b.p,8,16,f);b.t.resize(h[1]);fread(b.t.data(),sizeof(T3),h[1],f);b.build();b.rot0={b.p[0],b.p[1],b.p[2]};b.ax={b.p[3],b.p[4],b.p[5]};if(b.ty==1){b.w=b.ax.n();b.ax=b.ax*(1/b.w);}if(b.ty==3){b.ang=b.p[12];}if(b.ty==4){FILE*g=fopen("gear60.bin","rb");GA.pit=GB.pit=2*M_PI/60;GA.rd(g);GB.rd(g);fclose(g);b.ang=0;}B.push_back(move(b));}
 vector<Ball>S;{ifstream i(a[2]);Ball b;int c;while(i>>c>>b.t0>>b.p.x>>b.p.y>>b.p.z>>b.v.x>>b.v.y>>b.v.z){b.col=c;b.w={0,0,0};S.push_back(b);}}
 D T=atof(a[4]),tx=atof(a[5])*PI_/180,ty=atof(a[6])*PI_/180,mu=atof(a[7]),crr=atof(a[8]),e=atof(a[9]),dt=n>10?atof(a[10]):4e-5;if(n>11){MASS=atof(a[11]);IB=.4*MASS*16;}V G{9810*sin(tx),9810*sin(ty),-9810*sqrt(1-sin(tx)*sin(tx)-sin(ty)*sin(ty))};
 D K=4e7;D le=log(e),z=-le/sqrt(PI_*PI_+le*le),Cn=2*z*sqrt(K*MASS),Ct=.06*MASS/dt,Cr=.05*IB/dt;int N=S.size(),nb=B.size();for(auto&s:S){s.c.resize(nb);s.cp.assign(nb,V{1e9,0,0});}
 FILE*o=fopen(a[3],"wb");int hd[3]={N,0,0};for(auto&b:B)if(b.ty>=3)hd[1]++;fwrite(hd,4,3,o);long st=lround(T/dt);int every=lround(.01/dt);vector<V>F(N),M(N);struct C{D d;V n,q;int b;};vector<C>cs;vector<D>fm(N,0);
 for(long k=0;k<=st;k++){D t=k*dt;for(auto&b:B){if(b.ty==1)b.ang=b.w*t;if(b.ty==2){D w=b.p[8];b.s=b.p[6]*cos(w*t)+b.p[7]*sin(w*t);b.sv=w*(-b.p[6]*sin(w*t)+b.p[7]*cos(w*t));}b.tq=0;}
  if(k%every==0){float ft=t;fwrite(&ft,4,1,o);for(int i=0;i<N;i++){float q[4]={(float)S[i].p.x,(float)S[i].p.y,(float)S[i].p.z,(float)(fm[i]/9.81e6)};fwrite(q,4,4,o);fm[i]=0;}for(auto&b:B)if(b.ty>=3){float q=b.ang;fwrite(&q,4,1,o);}}
  for(int i=0;i<N;i++){auto&s=S[i];if(!s.on||t<s.t0)continue;F[i]=G*MASS;M[i]={0,0,0};cs.clear();
   for(int j=0;j<nb;j++){auto&b=B[j];V c=b.tol(s.p);if((c-s.cp[j]).n()>.45){b.near(c,R+.5,s.c[j]);s.cp[j]=c;}size_t c0=cs.size();for(int q:s.c[j]){V p=closest(c,b.t[q]),d=c-p;D l=d.n();if(l<R&&l>1e-6)cs.push_back({R-l,b.tow(d*(1/l)),{0,0,0},j});}
    sort(cs.begin()+c0,cs.end(),[](const C&x,const C&y){return x.d>y.d;});size_t m=c0;for(size_t q=c0;q<cs.size();q++){bool ok=true;for(size_t r=c0;r<m;r++)if(cs[r].n.dot(cs[q].n)>.94){ok=false;break;}if(ok)cs[m++]=cs[q];}cs.resize(m);}
   for(auto&c:cs){auto&b=B[c.b];V q=s.p-c.n*(R-c.d),r=c.n*-(R-c.d),u=s.v+s.w.X(r)-b.vel(q);D vn=u.dot(c.n),fn=max(0.,K*c.d-Cn*vn);V vt=u-c.n*vn;D l=vt.n(),ft=min(Ct*l,mu*fn);V ff=c.n*fn;if(l>1e-9)ff=ff-vt*(ft/l);F[i]=F[i]+ff;M[i]=M[i]+r.X(ff);V wr=s.w-(b.ty==1||b.ty>=3?b.ax*b.w:V{0,0,0});D wl=wr.n();if(wl>1e-9)M[i]=M[i]-wr*(min(Cr*wl,crr*R*fn)/wl);fm[i]=max(fm[i],fn);if(b.ty>=3)b.tq-=(q-b.rot0).X(ff).dot(b.ax);}}
  for(int i=0;i<N;i++)for(int j=i+1;j<N;j++){auto&x=S[i],&y=S[j];if(!x.on||!y.on||t<x.t0||t<y.t0)continue;V d=x.p-y.p;D l=d.n();if(l>=2*R||l<1e-6)continue;V c=d*(1/l);V u=x.v-y.v-(x.w+y.w).X(c)*R;D vn=u.dot(c),fn=max(0.,K*.5*(2*R-l)-Cn*.7*vn);V vt=u-c*vn;D vl=vt.n(),ft=min(Ct*.5*vl,min(mu,.2)*fn);V ff=c*fn;if(vl>1e-9)ff=ff-vt*(ft/vl);F[i]=F[i]+ff;F[j]=F[j]-ff;V q=(c*-R).X(ff);M[i]=M[i]+q;M[j]=M[j]+q;}
  for(int i=0;i<N;i++){auto&s=S[i];if(!s.on||t<s.t0)continue;s.v=s.v+F[i]*(dt/MASS);s.w=s.w+M[i]*(dt/IB);s.p=s.p+s.v*dt;if(s.p.z<-60||fabs(s.p.x)>400||fabs(s.p.y)>400)s.on=false;}
  for(auto&b:B)if(b.ty==4){Body&a=B[(int)b.p[6]];D C=b.rot0.z-a.rot0.z+b.p[10],A1=-a.ang*a.ax.y,A2=-b.ang*b.ax.y,w1=-a.w*a.ax.y,w2=-b.w*b.ax.y,Kg=2e7,T=0; // angles counter-clockwise seen from the front; plane x,z
   D bf=0;auto con=[&](D x,D z,D nx,D nz,D d,D sg){ // n = outward normal of the gear being entered; force on wheel 2 = sg*n
     D vx=-w2*(z-C)+w1*z,vz=w2*x-w1*x,vn=(vx*nx+vz*nz)*sg,f=max(0.,Kg*d-2e3*vn);D ux=vx-vn*sg*nx,uz=vz-vn*sg*nz,l=hypot(ux,uz),fx=sg*nx*f,fz=sg*nz*f;if(l>1e-6){D m=min(.25*f,2e2*l);fx-=ux/l*m;fz-=uz/l*m;}D q=x*fz-(z-C)*fx;if(fabs(q)>0){T+=q;bf+=f;}};
   for(int s=0;s<2;s++){const Gear&P=s?GB:GA,&Q=s?GA:GB;D ap=s?A2:A1,aq=s?A1:A2,op=s?C:0,oq=s?0:C;D look=s?-M_PI/2:M_PI/2;int k0=(int)floor((look-ap)/P.pit+.5);D bd=0,bx=0,bz=0,bnx=0,bnz=0;D wd[2]={0,0},w_[2][4];
    D caq=cos(aq),saq=sin(aq);for(int k=k0-2;k<=k0+2;k++){D c=cos(ap+k*P.pit),sn=sin(ap+k*P.pit);for(auto&v:P.v){D x=v[0]*c-v[1]*sn,z=v[0]*sn+v[1]*c+op;D X=x,Z=z-oq;if(X*X+Z*Z>961.5)continue;D cq=caq,sq=saq,d,nx,ny;if(!Q.hit(X*cq+Z*sq,-X*sq+Z*cq,d,nx,ny))continue;D n1=nx*cq-ny*sq,n2=nx*sq+ny*cq;int side=n1>0;if(d>wd[side]){wd[side]=d;w_[side][0]=x;w_[side][1]=z;w_[side][2]=n1;w_[side][3]=n2;}}}
    for(int e=0;e<2;e++)if(wd[e]>0)con(w_[e][0],w_[e][1],w_[e][2],w_[e][3],wd[e],s?1.:-1.);}
   b.fmax=max(b.fmax,bf);D q=-T*b.ax.y+b.tq,fr=b.p[8]; // about the rotor axis
   D dw=q/b.p[7]*dt;b.w+=dw;D m=fr/b.p[7]*dt;b.w=fabs(b.w)<=m?0:b.w-copysign(m,b.w);b.ang+=b.w*dt;
   if(k%every==0&&getenv("GLOG"))fprintf(stderr,"%.3f %.5f %.5f %.4f\n",t,A1,A2,bf/9.81e6);}
  for(auto&b:B)if(b.ty==3){V c=b.rotv({b.p[7],b.p[8],b.p[9]},b.ang);D q=b.tq+c.X(G*b.p[6]).dot(b.ax)-b.p[11]*b.w,I=b.p[10],kl=I*4e5,cl=2*.5*sqrt(kl*I);if(b.ang<b.p[12])q+=kl*(b.p[12]-b.ang)-cl*b.w;if(b.ang>b.p[13])q+=kl*(b.p[13]-b.ang)-cl*b.w;b.w+=q/I*dt;b.ang+=b.w*dt;}
 }
 fclose(o);}
