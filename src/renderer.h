// Deferred Metal renderer: clustered lighting, hardware ray-traced shadows and
// reflections, MetalFX temporal upscaling, bloom.
#pragma once
#import <Metal/Metal.h>
#import <simd/simd.h>
#include "scene.h"

@interface NSRenderer : NSObject
- (instancetype)initWithDevice:(id<MTLDevice>)device shaderPath:(NSString *)path scene:(const Scene &)scene;
/// Render one frame into `target` (BGRA8Unorm_sRGB). Blocks until done when `wait` is YES.
- (void)renderTo:(id<MTLTexture>)target frame:(const FrameData &)frame time:(float)t drawable:(id<MTLDrawable>)drawable wait:(BOOL)wait;
@property(nonatomic) BOOL rayTracing;      // default YES
@property(nonatomic) BOOL upscale;         // MetalFX temporal upscaling, default YES
@property(nonatomic) float renderScale;    // internal resolution scale when upscaling (default 0.67)
@property(nonatomic) float jitterSign;     // debugging aid
@property(nonatomic) BOOL fullRes;          // photo mode: render every output pixel (no upscaling from a smaller picture)
@property(nonatomic) simd_float4 grade;     // exposure, contrast, saturation, vignette (1, 1, 1, 1 = as driven)
@property(nonatomic) simd_float4 grade2;    // colour temperature, filter number, brightness, sepia (all 0 = as driven)
@property(nonatomic) float shutter;         // motion blur length (1 = as driven, 0 = none)
@property(nonatomic) simd_float3 panShift;   // photo mode: how far the camera 'moved' last frame (it pans with the car, so the background streaks)
@property(nonatomic) BOOL pan;
@property(nonatomic) int stillJitter;       // >= 0: sub-pixel offset number for a multi-frame still; -1 = off
@property(nonatomic, readonly) NSUInteger lightCount;
@property(nonatomic, readonly) NSUInteger triangleCount;
@property(nonatomic, readonly) double lastGPUms;
@property(nonatomic, readonly) CGSize renderSize;
@end
