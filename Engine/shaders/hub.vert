#version 330 core
// One continuous fluted tube. The curve has a closed, non-singular tangent frame.
out vec3 normal;
out vec3 worldPos;
out float seam;
const float tau=6.28318530718;
vec3 curve(float t){
    return vec3(sin(t)+2.*sin(2.*t),cos(t)-2.*cos(2.*t),-1.08*sin(3.*t));
}
mat2 spin(float a){return mat2(cos(a),sin(a),-sin(a),cos(a));}
void main(){
    const ivec2 corners[6]=ivec2[6](ivec2(0,0),ivec2(1,0),ivec2(1,1),ivec2(1,1),ivec2(0,1),ivec2(0,0));
    ivec2 id=ivec2(gl_InstanceID,gl_VertexID/6)+corners[gl_VertexID%6];
    float t=float(id.x)*tau/1440.;
    float u=float(id.y)*tau/96.;
    vec3 T=normalize(curve(t+.001)-curve(t-.001));
    vec3 B=normalize(cross(T,vec3(0,0,1)));
    vec3 R=cos(u)*B+sin(u)*cross(B,T);
    float phase=t*180.;
    seam=.5+.5*cos(phase);
    vec3 p=curve(t)+R*(.67+.038*seam);
    vec3 n=normalize(R+.76*sin(phase)*T);
    p.xz=spin(.39)*p.xz; n.xz=spin(.39)*n.xz;
    p.yz=spin(-.21)*p.yz; n.yz=spin(-.21)*n.yz;
    p.xy=spin(.46)*p.xy; n.xy=spin(.46)*n.xy;
    worldPos=p;normal=n;
    gl_Position=vec4((p.xy+vec2(.12,.22))/vec2(2.64,3.96),-p.z*.2,1.);
}
