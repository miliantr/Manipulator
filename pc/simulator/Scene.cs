using System;
using System.IO;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Media.Media3D;
using System.Collections.Generic;

// Mesh local axes: across link, along hinge, along link. Positions are in mm.
sealed class Scene {
    readonly Viewport3D view;
    readonly Model3DGroup world=new Model3DGroup();
    readonly PerspectiveCamera camera=new PerspectiveCamera();
    readonly MeshGeometry3D[] parts=new MeshGeometry3D[6];
    readonly MeshGeometry3D box=Primitive(4), barrel=Primitive(32);
    readonly List<Action> updates=new List<Action>();
    readonly Point3D[] points=new Point3D[7];
    readonly Vector3D[] normal=new Vector3D[7],along=new Vector3D[7];
    Vector3D hinge;
    const double DefaultZoom=1.27;
    double az=-62,el=19,zoom=DefaultZoom;
    Point prev;
    public Scene(Viewport3D viewport,string path) {
        view=viewport;view.Camera=camera;
        view.Children.Add(new ModelVisual3D {Content=world});
        world.Children.Add(new AmbientLight(Color.FromRgb(116,123,136)));
        world.Children.Add(new DirectionalLight(Colors.White,new Vector3D(-.6,.75,-1)));
        world.Children.Add(new DirectionalLight(Color.FromRgb(108,150,180),new Vector3D(.8,-.4,-.3)));
        using(var reader=new BinaryReader(File.OpenRead(path))) {
            for(int i=0;i<6;i++) {
                int n=reader.ReadInt32(),indexes=reader.ReadInt32();
                var mesh=parts[i]=new MeshGeometry3D();
                for(int k=0;k<n;k++)mesh.Positions.Add(new Point3D(reader.ReadSingle(),reader.ReadSingle(),reader.ReadSingle()));
                for(int k=0;k<indexes;k++)mesh.TriangleIndices.Add(reader.ReadInt32());
                mesh.Freeze();
            }
        }
        // World frame, one cell = 50 mm.
        for(int i=-6;i<=6;i++){
            Fixed(box,i*50,0,-1,1.05,600,.8,i==0?"#489783":"#CDDCE5");
            Fixed(box,0,i*50,-1,600,1.05,.8,i==0?"#DC826B":"#CDDCE5");
        }
        Fixed(barrel,0,0,4,100,100,8,"#233C53");
        Fixed(barrel,0,0,12,84,84,10,"#426078");
        Fixed(barrel,0,0,19,90,90,5,"#04AEAA");
        Fixed(barrel,0,0,26,80,80,12,"#24394B");
        Attach(1,parts[0],0,0,-35,88,88,12,"#476B80",1);
        Attach(1,parts[1],0,0,-16,48,70,17,"#0E7487",1);
        for(int j=1;j<=3;j++) {
            Attach(j,barrel,0,0,0,34,41,34,"#12354D",1);
            Attach(j,box,0,0,18,24,32,31,"#1C405A",0);
            for(int s=-1;s<=1;s+=2){
                Attach(j,barrel,0,22*s,0,28,5,28,"#08949B",1);
                Attach(j,barrel,0,25*s,0,20,3,20,"#E7F2F9",1);
                Attach(j,barrel,0,27*s,0,10,2,10,"#FF8D40",1);
                Attach(j,barrel,0,28.3*s,0,5,1,5,"#1F3C54",1);
            }
            if(j==3)break;
            Attach(j,box,0,0,51,17,26,57,"#468FA3",0);
            for(int s=-1;s<=1;s+=2){
                Attach(j,parts[s<0?2:3],0,18*s,45,24,5,82,"#ACCDD7",1);
                Attach(j,box,0,20.8*s,49,6,1,30,"#016D82",0);
            }
        }
        Attach(3,box,0,0,41,26,29,42,"#38A6AD",0);
        Attach(3,box,0,0,58,22,55,14,"#192F4A",0);
        for(int j=5;j<7;j++){
            Attach(j,parts[j-1],0,0,20,10,10,50,"#41617B",3);
            Attach(j,box,0,0,38,10,6,22,"#F18842",0);
        }
        var mark=Make(barrel,"#F47939");
        updates.Add(delegate {
            var p=points[4];
            mark.Transform=new MatrixTransform3D(new Matrix3D(8,0,0,0,0,8,0,0,0,0,2,0,p.X,p.Y,1,1));
        });
        for(int i=1;i<=16;i++) {
            double t=i/17.0;
            var dot=Make(barrel,"#DB793A");
            updates.Add(delegate{
                var p=points[4];
                dot.Transform=new MatrixTransform3D(new Matrix3D(1.7,0,0,0,0,1.7,0,0,0,0,Math.Max(1,p.Z/38),0,p.X,p.Y,t*p.Z,1));
            });
        }
        var host=(FrameworkElement)view.Parent;
        host.MouseLeftButtonDown+=(s,e)=>{prev=e.GetPosition(host);host.CaptureMouse();};
        host.MouseLeftButtonUp+=(s,e)=>host.ReleaseMouseCapture();
        host.MouseMove+=(s,e)=>{
            if(!host.IsMouseCaptured)return;
            Point p=e.GetPosition(host);
            az-=(p.X-prev.X)*.45;el=Math.Max(-5,Math.Min(87,el+(p.Y-prev.Y)*.35));prev=p;Camera();
        };
        host.MouseWheel+=(s,e)=>{zoom=Math.Min(2.6,Math.Max(.55,zoom*Math.Pow(1.12,e.Delta/120.0)));Camera();};
        view.SizeChanged+=(s,e)=>Camera();Camera();
    }
    public void Reset(){az=-62;el=19;zoom=DefaultZoom;Camera();}
    void Camera(){
        double a=az*Math.PI/180,b=el*Math.PI/180;
        Vector3D eye=new Vector3D(Math.Cos(a)*Math.Cos(b),Math.Sin(a)*Math.Cos(b),Math.Sin(b));
        camera.LookDirection=-eye;camera.UpDirection=new Vector3D(0,0,1);
        camera.Position=new Point3D(62,0,151)+eye*(870/zoom);
        double aspect=view.ActualWidth/Math.Max(1,view.ActualHeight);
        camera.FieldOfView=Math.Atan(Math.Max(.364,.30*aspect))*360/Math.PI;
        camera.NearPlaneDistance=5;camera.FarPlaneDistance=2600;
    }
    public void Draw(double[] q) {
        double[] xyz=Arm.Points(q);
        for(int j=0;j<5;j++)points[j]=new Point3D(xyz[3*j],xyz[3*j+1],xyz[3*j+2]);
        double yaw=(q[0]-159.736)*Math.PI/180;
        hinge=new Vector3D(-Math.Sin(yaw),Math.Cos(yaw),0);
        for(int j=1;j<=3;j++){
            along[j]=points[j+1]-points[j];along[j].Normalize();
            normal[j]=Vector3D.CrossProduct(hinge,along[j]);
        }
        for(int j=5;j<7;j++){
            points[j]=points[3]+along[3]*65+hinge*((j==5?-1:1)*(4+17*(1-q[4]/90)));
            normal[j]=normal[3];along[j]=along[3];
        }
        foreach(var f in updates)f();
    }
    GeometryModel3D Make(MeshGeometry3D m,string color){
        var mat=new DiffuseMaterial(new SolidColorBrush((Color)ColorConverter.ConvertFromString(color)));
        mat.Freeze();
        var model=new GeometryModel3D(m,mat){BackMaterial=mat};world.Children.Add(model);return model;
    }
    void Fixed(MeshGeometry3D mesh,double x,double y,double z,double w,double d,double h,string color) {
        var g=Make(mesh,color);
        g.Transform=new MatrixTransform3D(new Matrix3D(w,0,0,0,0,d,0,0,0,0,h,0,x,y,z,1));
    }
    void Attach(int j,MeshGeometry3D mesh,double x,double y,double z,double w,double d,double h,string color,int orientation){
        var model=Make(mesh,color);
        var transform=new MatrixTransform3D();model.Transform=transform;
        updates.Add(delegate{
            Vector3D u=normal[j],v=hinge,l=along[j];
            if(mesh==parts[0] || mesh==parts[1]){l=new Vector3D(0,0,1);u=Vector3D.CrossProduct(v,l);}
            Point3D p=points[j]+u*x+v*y+l*z;
            u*=w; v*=d; l*=h;
            Vector3D a=u,b=v,c=l;
            if(orientation==1){b=l;c=-v;}
            if(orientation==3){a=l;b=v;c=-u;}
            transform.Matrix=new Matrix3D(a.X,a.Y,a.Z,0,b.X,b.Y,b.Z,0,c.X,c.Y,c.Z,0,p.X,p.Y,p.Z,1);
        });
    }
    static MeshGeometry3D Primitive(int n){
        var m=new MeshGeometry3D();
        for(int i=0;i<n;i++){
            double a=2*Math.PI*(i+.5)/n,b=2*Math.PI*(i+1.5)/n,r=n==4?Math.Sqrt(.5):.5;
            double x=Math.Cos(a)*r,y=Math.Sin(a)*r,X=Math.Cos(b)*r,Y=Math.Sin(b)*r;
            Point3D p=new Point3D(x,y,-.5),q=new Point3D(X,Y,-.5),s=new Point3D(X,Y,.5),t=new Point3D(x,y,.5);
            foreach(var v in new[]{p,q,s,p,s,t,t,s,new Point3D(0,0,.5),q,p,new Point3D(0,0,-.5)})m.Positions.Add(v);
        }
        m.Freeze();return m;
    }
}
