#include "task6.h"
#include "task1.h"
#include "task3.h"
#include "config.h"

#include <GL/gl.h>
#include <GL/glu.h>
#include <GLFW/glfw3.h>

#include <iostream>
#include <cmath>
#include <vector>
#include <string>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ═════════════════════════════════════════════════════════════════════════════
// SECTION 1 — WIREFRAME GEOMETRY
// ═════════════════════════════════════════════════════════════════════════════

std::vector<Line3D> buildCube(float cx, float cy, float size)
{
    float h = size/2.f, zlo = -0.2f, zhi = zlo-size;
    cv::Point3f v[8]={
        {cx-h,cy-h,zlo},{cx+h,cy-h,zlo},{cx+h,cy+h,zlo},{cx-h,cy+h,zlo},
        {cx-h,cy-h,zhi},{cx+h,cy-h,zhi},{cx+h,cy+h,zhi},{cx-h,cy+h,zhi}};
    cv::Scalar cB(255,220,60), cT(255,255,255), cP(200,100,40);
    std::vector<Line3D> L;
    for(auto[a,b]:std::vector<std::pair<int,int>>{{0,1},{1,2},{2,3},{3,0}}) L.push_back({v[a],v[b],cB,2});
    for(auto[a,b]:std::vector<std::pair<int,int>>{{4,5},{5,6},{6,7},{7,4}}) L.push_back({v[a],v[b],cT,2});
    for(auto[a,b]:std::vector<std::pair<int,int>>{{0,4},{1,5},{2,6},{3,7}}) L.push_back({v[a],v[b],cP,2});
    return L;
}

std::vector<Line3D> buildSphere(float cx, float cy, float radius, int stacks, int slices)
{
    float zc=-radius-0.2f;
    auto V=[&](int s,int t)->cv::Point3f{
        float phi=float(M_PI)*s/stacks, theta=2.f*float(M_PI)*t/slices;
        return{cx+radius*std::sin(phi)*std::cos(theta),
               cy+radius*std::sin(phi)*std::sin(theta),
               zc+radius*std::cos(phi)};};
    std::vector<Line3D> L;
    for(int s=1;s<stacks;++s){
        int g=int(80+175*(1.f-std::abs(float(s)/stacks-0.5f)*2.f));
        cv::Scalar col(40,g,40);
        for(int t=0;t<slices;++t) L.push_back({V(s,t),V(s,(t+1)%slices),col,1});
    }
    for(int t=0;t<slices;++t){
        cv::Scalar col(60,255,120);
        for(int s=0;s<stacks;++s) L.push_back({V(s,t),V(s+1,t),col,1});
    }
    return L;
}

std::vector<Line3D> buildIcosahedron(float cx, float cy, float radius)
{
    float zc=-radius-0.2f, phi=(1.f+std::sqrt(5.f))/2.f;
    std::vector<cv::Point3f> v;
    auto add=[&](float x,float y,float z){
        float l=std::sqrt(x*x+y*y+z*z);
        v.push_back({cx+radius*x/l, cy+radius*y/l, zc+radius*z/l});};
    add(0,1,phi);add(0,-1,phi);add(0,1,-phi);add(0,-1,-phi);
    add(1,phi,0);add(-1,phi,0);add(1,-phi,0);add(-1,-phi,0);
    add(phi,0,1);add(-phi,0,1);add(phi,0,-1);add(-phi,0,-1);
    const std::vector<std::pair<int,int>> E={
        {0,1},{0,4},{0,5},{0,8},{0,9},{1,6},{1,7},{1,8},{1,9},
        {2,3},{2,4},{2,5},{2,10},{2,11},{3,6},{3,7},{3,10},{3,11},
        {4,5},{4,8},{4,10},{5,9},{5,11},{6,7},{6,8},{6,10},{7,9},{7,11},{8,10},{9,11}};
    std::vector<Line3D> L; int i=0;
    for(auto[a,b]:E){
        float t=float(i++)/E.size();
        L.push_back({v[a],v[b],cv::Scalar(int(20+40*t),int(140+115*t),int(220+35*t)),2});
    }
    return L;
}

std::vector<Line3D> buildOctahedron(float cx, float cy, float radius)
{
    float zc=-radius-0.2f;
    cv::Point3f V[6]={
        {cx+radius,cy,zc},{cx-radius,cy,zc},{cx,cy+radius,zc},
        {cx,cy-radius,zc},{cx,cy,zc+radius},{cx,cy,zc-radius}};
    const std::vector<std::pair<int,int>> E={
        {0,2},{2,1},{1,3},{3,0},{0,5},{1,5},{2,5},{3,5},{0,4},{1,4},{2,4},{3,4}};
    std::vector<Line3D> L; int i=0;
    cv::Scalar cE(200,60,255),cT(80,180,255),cB(255,100,200);
    for(auto[a,b]:E){cv::Scalar c=(i<4)?cE:(i<8)?cT:cB; L.push_back({V[a],V[b],c,2}); ++i;}
    return L;
}

void drawVirtualObject(cv::Mat& frame,
                       const std::vector<Line3D>& lines,
                       const cv::Mat& K, const cv::Mat& D,
                       const cv::Mat& rvec, const cv::Mat& tvec)
{
    if(lines.empty()) return;
    std::vector<cv::Point3f> pts3d;
    pts3d.reserve(lines.size()*2);
    for(const auto& s:lines){pts3d.push_back(s.a);pts3d.push_back(s.b);}
    std::vector<cv::Point2f> pts2d;
    cv::projectPoints(pts3d,rvec,tvec,K,D,pts2d);
    for(size_t i=0;i<lines.size();++i)
        cv::line(frame,pts2d[i*2],pts2d[i*2+1],lines[i].color,lines[i].thick,cv::LINE_AA);
}

// ═════════════════════════════════════════════════════════════════════════════
// SECTION 2 — OPENGL SHADED RENDERING HELPERS
// ═════════════════════════════════════════════════════════════════════════════

static void buildGLProjection(const cv::Mat& K, int w, int h,
                               float nearP, float farP)
{
    double fx=K.at<double>(0,0), fy=K.at<double>(1,1);
    double cx=K.at<double>(0,2), cy=K.at<double>(1,2);
    double m[16]={
         2.0*fx/w,        0,              0,                               0,
         0,               2.0*fy/h,       0,                               0,
         1.0-2.0*cx/w,    2.0*cy/h-1.0,  -(farP+nearP)/(farP-nearP),     -1,
         0,               0,             -2.0*farP*nearP/(farP-nearP),     0};
    glMatrixMode(GL_PROJECTION); glLoadMatrixd(m);
}

static void buildGLModelView(const cv::Mat& rvec, const cv::Mat& tvec)
{
    cv::Mat R; cv::Rodrigues(rvec,R);
    double mv[16]={
         R.at<double>(0,0), -R.at<double>(1,0), -R.at<double>(2,0), 0,
         R.at<double>(0,1), -R.at<double>(1,1), -R.at<double>(2,1), 0,
         R.at<double>(0,2), -R.at<double>(1,2), -R.at<double>(2,2), 0,
         tvec.at<double>(0),-tvec.at<double>(1),-tvec.at<double>(2), 1};
    glMatrixMode(GL_MODELVIEW); glLoadMatrixd(mv);
}

static GLuint g_bgTex = 0;

static void initBgTex()
{
    glGenTextures(1,&g_bgTex);
    glBindTexture(GL_TEXTURE_2D,g_bgTex);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
}

static void uploadBg(const cv::Mat& frame)
{
    cv::Mat rgb,flipped;
    cv::cvtColor(frame,rgb,cv::COLOR_BGR2RGB);
    cv::flip(rgb,flipped,0);
    glBindTexture(GL_TEXTURE_2D,g_bgTex);
    glTexImage2D(GL_TEXTURE_2D,0,GL_RGB,flipped.cols,flipped.rows,0,
                 GL_RGB,GL_UNSIGNED_BYTE,flipped.data);
}

static void drawBg(int w, int h)
{
    glPushAttrib(GL_ALL_ATTRIB_BITS);
    glDisable(GL_DEPTH_TEST); glDisable(GL_LIGHTING); glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D,g_bgTex);
    glMatrixMode(GL_PROJECTION); glPushMatrix(); glLoadIdentity(); glOrtho(0,w,0,h,-1,1);
    glMatrixMode(GL_MODELVIEW);  glPushMatrix(); glLoadIdentity();
    glColor3f(1,1,1);
    glBegin(GL_QUADS);
        glTexCoord2f(0,0);glVertex2i(0,0); glTexCoord2f(1,0);glVertex2i(w,0);
        glTexCoord2f(1,1);glVertex2i(w,h); glTexCoord2f(0,1);glVertex2i(0,h);
    glEnd();
    glMatrixMode(GL_PROJECTION);glPopMatrix();
    glMatrixMode(GL_MODELVIEW); glPopMatrix();
    glPopAttrib();
}

static void setupLight()
{
    glEnable(GL_LIGHTING); glEnable(GL_LIGHT0);
    glEnable(GL_DEPTH_TEST); glEnable(GL_NORMALIZE);
    GLfloat lp[]={1.f,2.f,-3.f,0.f}, la[]={0.15f,0.15f,0.18f,1.f};
    GLfloat ld[]={0.85f,0.85f,0.80f,1.f}, ls[]={1.f,1.f,1.f,1.f};
    glLightfv(GL_LIGHT0,GL_POSITION,lp); glLightfv(GL_LIGHT0,GL_AMBIENT,la);
    glLightfv(GL_LIGHT0,GL_DIFFUSE,ld);  glLightfv(GL_LIGHT0,GL_SPECULAR,ls);
}

static void setMat(float r,float g,float b,float sh=48.f)
{
    GLfloat a[]={r*.25f,g*.25f,b*.25f,1.f}, d[]={r,g,b,1.f}, s[]={.6f,.6f,.6f,1.f};
    glMaterialfv(GL_FRONT_AND_BACK,GL_AMBIENT,a);
    glMaterialfv(GL_FRONT_AND_BACK,GL_DIFFUSE,d);
    glMaterialfv(GL_FRONT_AND_BACK,GL_SPECULAR,s);
    glMaterialf (GL_FRONT_AND_BACK,GL_SHININESS,sh);
}

// Flat-normal triangle helper
static void glTri(const float* a,const float* b,const float* c)
{
    float u[3]={b[0]-a[0],b[1]-a[1],b[2]-a[2]};
    float v[3]={c[0]-a[0],c[1]-a[1],c[2]-a[2]};
    float n[3]={u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]};
    float l=std::sqrt(n[0]*n[0]+n[1]*n[1]+n[2]*n[2]);
    if(l>1e-6f){n[0]/=l;n[1]/=l;n[2]/=l;}
    glNormal3fv(n); glVertex3fv(a); glVertex3fv(b); glVertex3fv(c);
}

static void glSolidCube(float s)
{
    float h=s*.5f;
    const float F[6][4][3]={
        {{-h,-h,h},{h,-h,h},{h,h,h},{-h,h,h}},
        {{h,-h,-h},{-h,-h,-h},{-h,h,-h},{h,h,-h}},
        {{-h,-h,-h},{-h,-h,h},{-h,h,h},{-h,h,-h}},
        {{h,-h,h},{h,-h,-h},{h,h,-h},{h,h,h}},
        {{-h,h,h},{h,h,h},{h,h,-h},{-h,h,-h}},
        {{-h,-h,-h},{h,-h,-h},{h,-h,h},{-h,-h,h}}};
    glBegin(GL_TRIANGLES);
    for(int f=0;f<6;++f){glTri(F[f][0],F[f][1],F[f][2]);glTri(F[f][0],F[f][2],F[f][3]);}
    glEnd();
}

static void glSolidSphere(float r,int st,int sl)
{
    glBegin(GL_TRIANGLES);
    for(int s=0;s<st;++s){
        float p0=float(M_PI)*s/st, p1=float(M_PI)*(s+1)/st;
        for(int k=0;k<sl;++k){
            float t0=2.f*float(M_PI)*k/sl, t1=2.f*float(M_PI)*(k+1)/sl;
            float v00[3]={std::sin(p0)*std::cos(t0),std::cos(p0),std::sin(p0)*std::sin(t0)};
            float v10[3]={std::sin(p1)*std::cos(t0),std::cos(p1),std::sin(p1)*std::sin(t0)};
            float v11[3]={std::sin(p1)*std::cos(t1),std::cos(p1),std::sin(p1)*std::sin(t1)};
            float v01[3]={std::sin(p0)*std::cos(t1),std::cos(p0),std::sin(p0)*std::sin(t1)};
            glNormal3fv(v00);glVertex3f(r*v00[0],r*v00[1],r*v00[2]);
            glNormal3fv(v10);glVertex3f(r*v10[0],r*v10[1],r*v10[2]);
            glNormal3fv(v11);glVertex3f(r*v11[0],r*v11[1],r*v11[2]);
            glNormal3fv(v00);glVertex3f(r*v00[0],r*v00[1],r*v00[2]);
            glNormal3fv(v11);glVertex3f(r*v11[0],r*v11[1],r*v11[2]);
            glNormal3fv(v01);glVertex3f(r*v01[0],r*v01[1],r*v01[2]);
        }
    }
    glEnd();
}

static void glSolidIco(float r)
{
    const float phi=(1.f+std::sqrt(5.f))/2.f;
    auto N=[](float x,float y,float z,float* o){
        float l=std::sqrt(x*x+y*y+z*z);o[0]=x/l;o[1]=y/l;o[2]=z/l;};
    float raw[12][3]={{0,1,phi},{0,-1,phi},{0,1,-phi},{0,-1,-phi},
                      {1,phi,0},{-1,phi,0},{1,-phi,0},{-1,-phi,0},
                      {phi,0,1},{-phi,0,1},{phi,0,-1},{-phi,0,-1}};
    float v[12][3]; for(int i=0;i<12;++i)N(raw[i][0],raw[i][1],raw[i][2],v[i]);
    const int F[20][3]={{0,1,8},{0,8,4},{0,4,5},{0,5,9},{0,9,1},
                        {1,6,8},{8,6,10},{8,10,4},{4,10,2},{4,2,5},
                        {5,2,11},{5,11,9},{9,11,7},{9,7,1},{1,7,6},
                        {3,6,7},{3,10,6},{3,2,10},{3,11,2},{3,7,11}};
    glBegin(GL_TRIANGLES);
    for(auto& f:F){
        float a[3]={r*v[f[0]][0],r*v[f[0]][1],r*v[f[0]][2]};
        float b[3]={r*v[f[1]][0],r*v[f[1]][1],r*v[f[1]][2]};
        float c[3]={r*v[f[2]][0],r*v[f[2]][1],r*v[f[2]][2]};
        glTri(a,b,c);
    }
    glEnd();
}

static void glSolidOcta(float r)
{
    float v[6][3]={{r,0,0},{-r,0,0},{0,r,0},{0,-r,0},{0,0,r},{0,0,-r}};
    const int F[8][3]={{0,2,4},{0,4,3},{0,3,5},{0,5,2},
                       {1,4,2},{1,3,4},{1,5,3},{1,2,5}};
    glBegin(GL_TRIANGLES);
    for(auto& f:F) glTri(v[f[0]],v[f[1]],v[f[2]]);
    glEnd();
}

static void drawShadedShape(Shape shape, float cx, float cy)
{
    const float mats[4][3]={
        {0.20f,0.55f,1.00f},{0.10f,0.85f,0.40f},
        {1.00f,0.65f,0.10f},{0.85f,0.15f,0.75f}};
    int idx=static_cast<int>(shape);
    setMat(mats[idx][0],mats[idx][1],mats[idx][2]);
    glPushMatrix();
    glTranslatef(cx,cy,-2.0f);
    switch(shape){
        case Shape::CUBE:        glRotatef(15.f,1.f,0.f,0.f); glSolidCube(2.0f);        break;
        case Shape::SPHERE:      glSolidSphere(1.4f,24,32);                              break;
        case Shape::ICOSAHEDRON: glRotatef(20.f,1.f,.5f,0.f); glSolidIco(1.6f);         break;
        case Shape::OCTAHEDRON:  glRotatef(15.f,0.f,0.f,1.f); glSolidOcta(1.6f);        break;
    }
    glPopMatrix();
}

// ═════════════════════════════════════════════════════════════════════════════
// SECTION 3 — SHARED UI (shape panel + shade toggle button)
// ═════════════════════════════════════════════════════════════════════════════

static Shape     g_shape  = Shape::CUBE;
static bool      g_shaded = false;
static cv::Point g_mouse6(-1,-1);

// Layout constants
static const int SP_X=10, SP_Y=10, SP_W=170;
static const int SP_BTN_H=26, SP_PAD=4, SP_NUM=4;
// Extra toggle button below shape list
static const int TOG_H   = 28;
static const int SP_H    = 26 + SP_NUM*(SP_BTN_H+SP_PAD) + SP_PAD + SP_PAD + TOG_H + SP_PAD;

static const char* SHAPE_NAMES[4]={"1  Cube","2  Sphere","3  Icosahedron","4  Octahedron"};

static cv::Rect shapeBtn(int i)
{
    return{SP_X+SP_PAD, SP_Y+26+i*(SP_BTN_H+SP_PAD), SP_W-SP_PAD*2, SP_BTN_H};
}
static cv::Rect toggleBtn()
{
    int y = SP_Y+26+SP_NUM*(SP_BTN_H+SP_PAD)+SP_PAD;
    return{SP_X+SP_PAD, y, SP_W-SP_PAD*2, TOG_H};
}

static void onMouse6(int event,int x,int y,int,void*)
{
    g_mouse6={x,y};
    if(event!=cv::EVENT_LBUTTONDOWN) return;
    for(int i=0;i<SP_NUM;++i)
        if(shapeBtn(i).contains({x,y})) g_shape=static_cast<Shape>(i);
    if(toggleBtn().contains({x,y})) g_shaded=!g_shaded;
}

// Drawing helpers
static void fillRR(cv::Mat& img,cv::Rect r,int rad,cv::Scalar col,double a=1.0)
{
    cv::Rect safe=r&cv::Rect(0,0,img.cols,img.rows);
    if(safe.area()<=0) return;
    cv::Mat roi=img(safe),over=roi.clone();
    cv::rectangle(over,{rad,0,r.width-2*rad,r.height},col,cv::FILLED);
    cv::rectangle(over,{0,rad,r.width,r.height-2*rad},col,cv::FILLED);
    for(auto[cx,cy]:std::vector<std::pair<int,int>>{{rad,rad},{r.width-rad,rad},{rad,r.height-rad},{r.width-rad,r.height-rad}})
        cv::circle(over,{cx,cy},rad,col,cv::FILLED,cv::LINE_AA);
    cv::addWeighted(over,a,roi,1.0-a,0,roi);
}
static void strokeRR(cv::Mat& img,cv::Rect r,int rad,cv::Scalar col,int t=1)
{
    int x=r.x,y=r.y,w=r.width,h=r.height;
    cv::line(img,{x+rad,y},{x+w-rad,y},col,t,cv::LINE_AA);
    cv::line(img,{x+rad,y+h},{x+w-rad,y+h},col,t,cv::LINE_AA);
    cv::line(img,{x,y+rad},{x,y+h-rad},col,t,cv::LINE_AA);
    cv::line(img,{x+w,y+rad},{x+w,y+h-rad},col,t,cv::LINE_AA);
    cv::ellipse(img,{x+rad,y+rad},{rad,rad},180,0,90,col,t,cv::LINE_AA);
    cv::ellipse(img,{x+w-rad,y+rad},{rad,rad},270,0,90,col,t,cv::LINE_AA);
    cv::ellipse(img,{x+rad,y+h-rad},{rad,rad},90,0,90,col,t,cv::LINE_AA);
    cv::ellipse(img,{x+w-rad,y+h-rad},{rad,rad},0,0,90,col,t,cv::LINE_AA);
}

static cv::Scalar accent(int i)
{
    const cv::Scalar A[4]={{255,220,60},{40,200,40},{20,160,220},{200,60,220}};
    return A[i];
}

static void drawPanel(cv::Mat& frame)
{
    // Panel bg
    {
        cv::Rect safe=cv::Rect(SP_X,SP_Y,SP_W,SP_H)&cv::Rect(0,0,frame.cols,frame.rows);
        cv::Mat roi=frame(safe),bg(safe.height,safe.width,CV_8UC3,cv::Scalar(18,18,26));
        cv::addWeighted(roi,0.40,bg,0.60,0,roi);
    }
    strokeRR(frame,{SP_X,SP_Y,SP_W,SP_H},7,cv::Scalar(70,130,200),1);
    cv::putText(frame,"SHAPE",{SP_X+8,SP_Y+17},
                cv::FONT_HERSHEY_SIMPLEX,0.38,cv::Scalar(220,230,255),1,cv::LINE_AA);
    cv::circle(frame,{SP_X+SP_W-10,SP_Y+13},4,cv::Scalar(70,130,200),cv::FILLED,cv::LINE_AA);
    cv::line(frame,{SP_X,SP_Y+22},{SP_X+SP_W,SP_Y+22},cv::Scalar(45,45,60),1);

    // Shape buttons
    for(int i=0;i<SP_NUM;++i){
        cv::Rect br=shapeBtn(i);
        bool active=(static_cast<int>(g_shape)==i), hov=br.contains(g_mouse6);
        cv::Scalar ac=accent(i);
        if(active)      { fillRR(frame,br,5,cv::Scalar(ac[0]*.35,ac[1]*.35,ac[2]*.35),0.85); strokeRR(frame,br,5,ac,1); }
        else if(hov)    { fillRR(frame,br,5,cv::Scalar(40,50,70),0.80); strokeRR(frame,br,5,cv::Scalar(90,110,150),1); }
        else            { fillRR(frame,br,5,cv::Scalar(28,28,40),0.65); strokeRR(frame,br,5,cv::Scalar(55,55,72),1); }
        fillRR(frame,{br.x,br.y+3,3,br.height-6},1,active?ac:cv::Scalar(55,55,72));
        cv::Scalar tc=active?cv::Scalar(240,250,255):cv::Scalar(150,160,175);
        cv::putText(frame,SHAPE_NAMES[i],{br.x+10,br.y+br.height/2+5},
                    cv::FONT_HERSHEY_SIMPLEX,0.38,tc,1,cv::LINE_AA);
    }

    // Shade/Wireframe toggle button
    cv::Rect tb=toggleBtn();
    bool thov=tb.contains(g_mouse6);
    if(g_shaded){ fillRR(frame,tb,5,cv::Scalar(20,60,20),0.90); strokeRR(frame,tb,5,cv::Scalar(60,200,80),1); }
    else        { fillRR(frame,tb,5,cv::Scalar(28,28,40),0.75); strokeRR(frame,tb,5,cv::Scalar(80,80,120),1); }
    if(thov)      fillRR(frame,tb,5,cv::Scalar(40,80,60),0.40);

    const char* label=g_shaded?"[Tab] Wireframe":"[Tab] Shade";
    cv::Scalar lc=g_shaded?cv::Scalar(80,255,120):cv::Scalar(160,170,185);
    cv::putText(frame,label,{tb.x+8,tb.y+tb.height/2+5},
                cv::FONT_HERSHEY_SIMPLEX,0.36,lc,1,cv::LINE_AA);
}

// ═════════════════════════════════════════════════════════════════════════════
// SECTION 4 — MAIN LOOP
// ═════════════════════════════════════════════════════════════════════════════

void runTask6(int argc, char* argv[])
{
    cv::Mat K, D;
    if(!loadCalibration("calibration.yml",K,D)) return;

    cv::VideoCapture cap=openVideoSource(argc,argv);
    if(!cap.isOpened()){ std::cerr<<"[Task6][ERROR] Cannot open video source.\n"; return; }

    // Grab first frame to get dimensions
    cv::Mat firstFrame; cap>>firstFrame;
    if(firstFrame.empty()){ std::cerr<<"[Task6][ERROR] Empty first frame.\n"; return; }
    const int W=firstFrame.cols, H=firstFrame.rows;

    // ── Init GLFW / GL (needed only for shaded mode, but init once up front) ──
    bool glOK=false;
    GLFWwindow* glfwWin=nullptr;
    if(glfwInit()){
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);   // hidden — used only as GL context
        glfwWin=glfwCreateWindow(W,H,"GL Context",nullptr,nullptr);
        if(glfwWin){
            glfwMakeContextCurrent(glfwWin);
            glfwSwapInterval(0);
            glViewport(0,0,W,H);
            glClearColor(0,0,0,1);
            glShadeModel(GL_SMOOTH);
            initBgTex();
            glOK=true;
        }
    }
    if(!glOK)
        std::cout<<"[Task6] GLFW unavailable — shaded mode disabled.\n";

    // Build wireframe geometries
    const float cx=(BOARD_COLS-1)/2.f, cy=-float(BOARD_ROWS-1)/2.f;
    std::vector<Line3D> wf[4];
    wf[0]=buildCube(cx,cy,2.5f);
    wf[1]=buildSphere(cx,cy,1.5f,6,10);
    wf[2]=buildIcosahedron(cx,cy,1.8f);
    wf[3]=buildOctahedron(cx,cy,1.8f);

    const std::string WIN="Task 6 - Virtual Shapes";
    cv::namedWindow(WIN,cv::WINDOW_AUTOSIZE);
    cv::setMouseCallback(WIN,onMouse6);

    cv::Mat glReadback(H,W,CV_8UC3);

    std::cout<<"=== Task 6: Virtual Shapes ===\n"
             <<"  1-4     select shape\n"
             <<"  Tab     toggle wireframe / shaded\n"
             <<"  s       save snapshot | q/ESC quit\n\n";

    int saved=0;
    cv::Mat frame=firstFrame.clone(), gray;
    bool firstDone=false;

    while(true){
        if(firstDone){ cap>>frame; if(frame.empty()) break; }
        firstDone=true;

        cv::cvtColor(frame,gray,cv::COLOR_BGR2GRAY);
        std::vector<cv::Point2f> corners;
        bool found=detectCorners(gray,corners);
        cv::Mat rvec,tvec;
        bool havePose=found && estimatePose(corners,K,D,rvec,tvec);

        const char* sNames[4]={"Cube","Sphere","Icosahedron","Octahedron"};
        bool useShaded = g_shaded && glOK;

        if(useShaded){
            // ── OpenGL shaded path ─────────────────────────────────────────
            glfwPollEvents();
            glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
            uploadBg(frame); drawBg(W,H);
            if(havePose){
                buildGLProjection(K,W,H,0.1f,100.f);
                buildGLModelView(rvec,tvec);
                setupLight();
                drawShadedShape(g_shape,cx,cy);
            }
            glReadPixels(0,0,W,H,GL_BGR,GL_UNSIGNED_BYTE,glReadback.data);
            cv::flip(glReadback,glReadback,0);
            glfwSwapBuffers(glfwWin);

            // Draw UI panel onto the readback
            drawPanel(glReadback);
            drawStatusBar(glReadback,
                          std::string("Task 6 | Shaded ")+sNames[static_cast<int>(g_shape)]+
                          (found?" - ACTIVE":" - SEARCHING..."),found);
            cv::imshow(WIN,glReadback);
        } else {
            // ── Wireframe path ─────────────────────────────────────────────
            cv::Mat display=frame.clone();
            if(havePose)
                drawVirtualObject(display,wf[static_cast<int>(g_shape)],K,D,rvec,tvec);
            drawPanel(display);
            drawStatusBar(display,
                          std::string("Task 6 | Wireframe ")+sNames[static_cast<int>(g_shape)]+
                          (found?" - ACTIVE":" - SEARCHING..."),found);
            cv::imshow(WIN,display);
        }

        int key=cv::waitKey(1)&0xFF;
        if(key=='q'||key==27) break;
        if(key>='1'&&key<='4') g_shape=static_cast<Shape>(key-'1');
        if(key==9) g_shaded=!g_shaded;   // Tab
        if(key=='s'){
            cv::Mat& out=useShaded?glReadback:frame;
            std::string fn="task6_snapshot_"+std::to_string(++saved)+".png";
            cv::imwrite(fn,out);
            std::cout<<"[Task6][SAVED] "<<fn<<"\n";
        }
        if(glfwWin) glfwPollEvents();  // keep GL context alive
    }

    if(glOK){ glDeleteTextures(1,&g_bgTex); glfwDestroyWindow(glfwWin); glfwTerminate(); }
    cap.release();
    cv::destroyAllWindows();
}