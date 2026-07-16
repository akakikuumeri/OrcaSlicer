#version 110

uniform sampler2D color_texture;
uniform sampler2D depth_texture;
uniform sampler2D ao_texture;
uniform vec2 inv_tex_size;
uniform float z_near;
uniform float z_far;
uniform int is_ortho;
uniform int composite_bed_contact;
uniform float blur_sharpness;
varying vec2 tex_coord;

float linearize_depth(float depth)
{
    if (depth >= .9999) return z_far;
    if (is_ortho != 0) return mix(z_near, z_far, depth);
    float z=depth*2.0-1.0;
    return (2.0*z_near*z_far)/(z_near+z_far-z*(z_far-z_near));
}
void main()
{
    vec3 base=texture2D(color_texture, tex_coord).rgb;
    float center_depth=linearize_depth(texture2D(depth_texture, tex_coord).r);
    vec2 sum=texture2D(ao_texture, tex_coord).rg*4.0; float weight_sum=4.0;
    vec2 taps[8];
    taps[0]=vec2(-1.,-1.); taps[1]=vec2(0.,-1.); taps[2]=vec2(1.,-1.); taps[3]=vec2(-1.,0.);
    taps[4]=vec2(1.,0.); taps[5]=vec2(-1.,1.); taps[6]=vec2(0.,1.); taps[7]=vec2(1.,1.);
    for(int i=0;i<8;++i) {
        vec2 uv=tex_coord+taps[i]*inv_tex_size;
        float depth_weight=exp(-abs(linearize_depth(texture2D(depth_texture,uv).r)-center_depth)*blur_sharpness);
        float spatial_weight=(abs(taps[i].x)+abs(taps[i].y)>1.5)?0.5:1.0;
        float weight=depth_weight*spatial_weight;
        sum+=texture2D(ao_texture,uv).rg*weight; weight_sum+=weight;
    }
    vec2 ao=sum/weight_sum;
    // The red filament and green bed-contact factors share one fullscreen
    // composite. Drawing them in separate opaque passes makes the bed pass
    // overwrite the filament AO everywhere outside the plate.
    float factor=clamp(ao.r,.42,1.0)*clamp(ao.g,.55,1.0);
    gl_FragColor=vec4(base*factor,1.0);
}
