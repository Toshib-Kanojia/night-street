#import "renderer.h"
#include "plants.inc"
#include "materials.inc"
#import <ImageIO/ImageIO.h>
#import <MetalFX/MetalFX.h>
#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

struct Uniforms {
  simd_float4x4 viewProj, viewProjNoJ, prevViewProj, invViewProj;
  simd_float4 camPos;   // xyz, time
  simd_float4 moonDir;  // xyz, wetness
  simd_float4 grid;     // x0, z0, cellSize, exposure
  simd_float4 gridDim;  // nx, nz, maxLightsPerCell, spotCount
  simd_float4 screen;   // renderW, renderH, frameIndex, rayTracing
  Spot spots[8];
  simd_float4 lens;     // focus distance, depth-of-field strength, motion-blur strength, unused
  simd_float4 grade;    // photo mode: exposure, contrast, saturation, vignette (1 = as driven)
  simd_float4 grade2;   // photo mode: colour temperature, filter, brightness, sepia (0 = as driven)
  simd_float4 env[12];  // time of day, weather and season (weather.cpp)
};
struct RTInst { uint32_t firstIndex, instance; };
struct BloomParams { simd_float4 p; };

static simd_float4x4 perspectiveRH(float fovY, float aspect, float nearZ, float farZ) {
  float ys = 1.f / tanf(fovY * 0.5f), xs = ys / aspect, zs = farZ / (nearZ - farZ);
  return simd_matrix(simd_make_float4(xs, 0, 0, 0), simd_make_float4(0, ys, 0, 0), simd_make_float4(0, 0, zs, -1), simd_make_float4(0, 0, nearZ * zs, 0));
}
static simd_float4x4 lookAtRH(simd_float3 eye, simd_float3 target, simd_float3 up) {
  simd_float3 z = simd_normalize(eye - target), x = simd_normalize(simd_cross(up, z)), y = simd_cross(z, x);
  return simd_matrix(simd_make_float4(x.x, y.x, z.x, 0), simd_make_float4(x.y, y.y, z.y, 0), simd_make_float4(x.z, y.z, z.z, 0),
                     simd_make_float4(-simd_dot(x, eye), -simd_dot(y, eye), -simd_dot(z, eye), 1));
}
static float halton(int i, int b) { float f = 1, r = 0; while (i > 0) { f /= b; r += f * (i % b); i /= b; } return r; }

static const float CELL = 8.f;
static const int MAX_PER_CELL = 64, BLOOM_LEVELS = 5, MAX_RT_INSTANCES = 320;

@implementation NSRenderer {
  id<MTLDevice> _device;
  id<MTLCommandQueue> _queue;
  id<MTLRenderPipelineState> _gbufferPSO, _lightingPSO, _postPSO, _bloomDownPSO, _bloomUpPSO, _particlePSO;
  id<MTLDepthStencilState> _depthState, _depthReadState;
  id<MTLBuffer> _vb, _ib, _lightBuf, _cellBuf, _lightIdxBuf;
  id<MTLTexture> _gAlbedo, _gNormal, _gEmissive, _gMotion, _gDepth, _hdr, _upscaled, _atlas, _photos, _plants, _matA, _matN, _models;
  id<MTLTexture> _bloom[BLOOM_LEVELS];
  id<MTLFXTemporalScaler> _scaler;
  // ray tracing
  std::vector<id<MTLAccelerationStructure>> _blas;
  std::unordered_map<uint32_t, uint32_t> _blasForRange;  // mesh first index → BLAS index
  id<MTLAccelerationStructure> _tlas;
  id<MTLBuffer> _tlasScratch;
  NSArray<id<MTLAccelerationStructure>> *_blasArray;
  MeshRange _staticRT, _staticAll;
  struct Tile { simd_float3 lo, hi; uint32_t first, count; bool detail, backdrop; };   // detail: small things (clutter, signs, frames) that only matter close up
  std::vector<Tile> _tiles;   // the static town cut into 128 m squares, so only what the camera can see is drawn
  CGSize _outSize;
  float _gridX0, _gridZ0;
  int _gridNX, _gridNZ, _frame;
  simd_float4x4 _prevViewProj;
  BOOL _resetHistory;
  float _pixelBudget;      // internal resolution in pixels; re-tuned at camera cuts from measured GPU time
  double _gpuAccum; int _gpuFrames;
}

- (id<MTLAccelerationStructure>)buildAS:(MTLAccelerationStructureDescriptor *)desc {
  MTLAccelerationStructureSizes sz = [_device accelerationStructureSizesWithDescriptor:desc];
  id<MTLAccelerationStructure> as = [_device newAccelerationStructureWithSize:sz.accelerationStructureSize];
  id<MTLBuffer> scratch = [_device newBufferWithLength:sz.buildScratchBufferSize options:MTLResourceStorageModePrivate];
  id<MTLCommandBuffer> cb = [_queue commandBuffer];
  id<MTLAccelerationStructureCommandEncoder> enc = [cb accelerationStructureCommandEncoder];
  [enc buildAccelerationStructure:as descriptor:desc scratchBuffer:scratch scratchBufferOffset:0];
  [enc endEncoding];
  [cb commit];
  [cb waitUntilCompleted];
  return as;
}
- (void)addBLAS:(MeshRange)r {
  if (r.count == 0) return;
  MTLAccelerationStructureTriangleGeometryDescriptor *g = [MTLAccelerationStructureTriangleGeometryDescriptor descriptor];
  g.vertexBuffer = _vb; g.vertexStride = sizeof(Vertex); g.vertexFormat = MTLAttributeFormatFloat3;
  g.indexBuffer = _ib; g.indexBufferOffset = r.first * sizeof(uint32_t); g.indexType = MTLIndexTypeUInt32;
  g.triangleCount = r.count / 3; g.opaque = YES;
  MTLPrimitiveAccelerationStructureDescriptor *d = [MTLPrimitiveAccelerationStructureDescriptor descriptor];
  d.geometryDescriptors = @[g];
  _blasForRange[r.first] = uint32_t(_blas.size());
  _blas.push_back([self buildAS:d]);
}

- (instancetype)initWithDevice:(id<MTLDevice>)device shaderPath:(NSString *)path scene:(const Scene &)scene {
  if (!(self = [super init])) return nil;
  _device = device;
  _queue = [device newCommandQueue];
  _rayTracing = device.supportsRaytracing;
  _upscale = YES; _renderScale = 0.67f; _jitterSign = 1; _resetHistory = YES; _pixelBudget = 0.72e6f; _grade = simd_make_float4(1, 1, 1, 1); _grade2 = simd_make_float4(0, 0, 0, 0); _shutter = 1; _stillJitter = -1; _gpuAccum = 0; _gpuFrames = 0;

  NSError *err = nil;
  NSString *src = [NSString stringWithContentsOfFile:path encoding:NSUTF8StringEncoding error:&err];
  if (!src) { NSLog(@"cannot read shaders at %@: %@", path, err); return nil; }
  { // the material library's layer numbers, by name, for the shaders
    NSMutableString *defs = [NSMutableString string];
    for (int i = 0; i < M_COUNT; i++) [defs appendFormat:@"#define M_%@ %d\n", [[NSString stringWithUTF8String:MATLIB[i].file] uppercaseString], i];
    if (src) src = [defs stringByAppendingString:src];
  }
  id<MTLLibrary> lib = [device newLibraryWithSource:src options:nil error:&err];
  if (!lib) { NSLog(@"shader compile failed:\n%@", err.localizedDescription); return nil; }

  MTLVertexDescriptor *vd = [MTLVertexDescriptor vertexDescriptor];
  vd.attributes[0].format = MTLVertexFormatFloat3;           vd.attributes[0].offset = 0;
  vd.attributes[1].format = MTLVertexFormatChar4Normalized;  vd.attributes[1].offset = 12;
  vd.attributes[2].format = MTLVertexFormatUChar4Normalized; vd.attributes[2].offset = 16;
  vd.attributes[3].format = MTLVertexFormatUChar4Normalized; vd.attributes[3].offset = 20;
  vd.attributes[4].format = MTLVertexFormatFloat2;           vd.attributes[4].offset = 24;
  vd.layouts[0].stride = sizeof(Vertex);

  auto pipeline = [&](NSString *vs, NSString *fs, std::vector<MTLPixelFormat> fmts, bool depth, bool additive, MTLVertexDescriptor *v) -> id<MTLRenderPipelineState> {
    MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
    d.vertexFunction = [lib newFunctionWithName:vs];
    d.fragmentFunction = [lib newFunctionWithName:fs];
    d.vertexDescriptor = v;
    for (size_t i = 0; i < fmts.size(); i++) d.colorAttachments[i].pixelFormat = fmts[i];
    if (additive) {
      d.colorAttachments[0].blendingEnabled = YES;
      d.colorAttachments[0].sourceRGBBlendFactor = MTLBlendFactorOne; d.colorAttachments[0].destinationRGBBlendFactor = MTLBlendFactorOne;
      d.colorAttachments[0].sourceAlphaBlendFactor = MTLBlendFactorOne; d.colorAttachments[0].destinationAlphaBlendFactor = MTLBlendFactorOne;
    }
    if (depth) d.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
    NSError *e = nil;
    id<MTLRenderPipelineState> p = [device newRenderPipelineStateWithDescriptor:d error:&e];
    if (!p) NSLog(@"pipeline %@/%@ failed: %@", vs, fs, e.localizedDescription);
    return p;
  };
  _gbufferPSO = pipeline(@"gbufferVS", @"gbufferFS", {MTLPixelFormatRGBA8Unorm, MTLPixelFormatRGBA16Float, MTLPixelFormatRGBA16Float, MTLPixelFormatRG16Float}, true, false, vd);
  _lightingPSO = pipeline(@"fullscreenVS", @"lightingFS", {MTLPixelFormatRGBA16Float}, false, false, nil);
  _bloomDownPSO = pipeline(@"fullscreenVS", @"bloomDownFS", {MTLPixelFormatRGBA16Float}, false, false, nil);
  _bloomUpPSO = pipeline(@"fullscreenVS", @"bloomUpFS", {MTLPixelFormatRGBA16Float}, false, true, nil);
  _postPSO = pipeline(@"fullscreenVS", @"postFS", {MTLPixelFormatBGRA8Unorm_sRGB}, false, false, nil);
  {
    // sprites: premultiplied alpha, depth-tested against the scene but not written
    MTLRenderPipelineDescriptor *d = [MTLRenderPipelineDescriptor new];
    d.vertexFunction = [lib newFunctionWithName:@"particleVS"];
    d.fragmentFunction = [lib newFunctionWithName:@"particleFS"];
    d.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
    d.colorAttachments[0].blendingEnabled = YES;
    d.colorAttachments[0].sourceRGBBlendFactor = MTLBlendFactorOne; d.colorAttachments[0].destinationRGBBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
    d.colorAttachments[0].sourceAlphaBlendFactor = MTLBlendFactorOne; d.colorAttachments[0].destinationAlphaBlendFactor = MTLBlendFactorOneMinusSourceAlpha;
    d.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
    _particlePSO = [device newRenderPipelineStateWithDescriptor:d error:&err];
    if (!_particlePSO) NSLog(@"particle pipeline: %@", err);
    MTLDepthStencilDescriptor *rd = [MTLDepthStencilDescriptor new];
    rd.depthCompareFunction = MTLCompareFunctionLess; rd.depthWriteEnabled = NO;
    _depthReadState = [device newDepthStencilStateWithDescriptor:rd];
  }
  if (!_gbufferPSO || !_lightingPSO || !_bloomDownPSO || !_bloomUpPSO || !_postPSO || !_particlePSO) return nil;

  MTLDepthStencilDescriptor *dd = [MTLDepthStencilDescriptor new];
  dd.depthCompareFunction = MTLCompareFunctionLess;
  dd.depthWriteEnabled = YES;
  _depthState = [device newDepthStencilStateWithDescriptor:dd];

  _vb = [device newBufferWithBytes:scene.verts.data() length:scene.verts.size() * sizeof(Vertex) options:MTLResourceStorageModeShared];
  // The town is far bigger than any one view of it: its triangles are regrouped by 128 m square (within the ray-traced and
  // the draw-only parts separately, so both stay contiguous) and each frame draws only the squares in front of the camera.
  std::vector<uint32_t> idx = scene.idx;
  {
    auto regroup = [&](MeshRange r) {
      const float T = 128.f;
      size_t nt = r.count / 3;
      if (!nt) return;
      std::vector<std::pair<uint32_t, uint32_t>> key(nt);
      for (size_t t = 0; t < nt; t++) {
        const uint32_t *q = &scene.idx[r.first + t * 3];
        float cx = (scene.verts[q[0]].p[0] + scene.verts[q[1]].p[0] + scene.verts[q[2]].p[0]) / 3, cz = (scene.verts[q[0]].p[2] + scene.verts[q[1]].p[2] + scene.verts[q[2]].p[2]) / 3;
        int ix = std::clamp(int(floorf(cx / T)) + 512, 0, 1023), iz = std::clamp(int(floorf(cz / T)) + 512, 0, 1023);
        // a triangle with no edge longer than 2.2 m is detail: invisible through the haze, so it is drawn only near the camera
        float longest = 0;
        for (int k = 0; k < 3; k++) { const float *a = scene.verts[q[k]].p, *b = scene.verts[q[(k + 1) % 3]].p; longest = std::max(longest, (a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2])); }
        bool backdrop = scene.verts[q[0]].mat == MAT_MOUNTAIN;   // the far ridges are scenery for the horizon: never dropped for distance
        key[t] = {uint32_t((backdrop ? 1 << 21 : longest < 2.2f * 2.2f ? 1 << 20 : 0) | (iz * 1024 + ix)), uint32_t(t)};
      }
      std::sort(key.begin(), key.end());
      for (size_t t = 0; t < nt; t++) {
        const uint32_t *q = &scene.idx[r.first + size_t(key[t].second) * 3];
        uint32_t at = r.first + uint32_t(t) * 3;
        idx[at] = q[0]; idx[at + 1] = q[1]; idx[at + 2] = q[2];
        if (t == 0 || key[t].first != key[t - 1].first) _tiles.push_back({simd_make_float3(1e9f, 1e9f, 1e9f), simd_make_float3(-1e9f, -1e9f, -1e9f), at, 0, ((key[t].first >> 20) & 1) != 0, ((key[t].first >> 21) & 1) != 0});
        Tile &tl = _tiles.back();
        tl.count += 3;
        for (int k = 0; k < 3; k++) { simd_float3 v = simd_make_float3(scene.verts[q[k]].p[0], scene.verts[q[k]].p[1], scene.verts[q[k]].p[2]); tl.lo = simd_min(tl.lo, v); tl.hi = simd_max(tl.hi, v); }
      }
    };
    regroup(scene.staticRT);
    regroup(scene.staticRaster);
  }
  _ib = [device newBufferWithBytes:idx.data() length:idx.size() * sizeof(uint32_t) options:MTLResourceStorageModeShared];
  _triangleCount = scene.idx.size() / 3;
  _staticRT = scene.staticRT;
  _staticAll = {scene.staticRT.first, scene.staticRT.count + scene.staticRaster.count};

  // plant pictures → one array: each layer holds the two baked views of one real tree or shrub model (see tools/plantbake.mm)
  {
    const int PW = 512, PH = 384, NP = int(sizeof(PLANTS) / sizeof(PLANTS[0]));
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm_sRGB width:PW height:PH mipmapped:YES];
    td.textureType = MTLTextureType2DArray; td.arrayLength = std::max(1, NP);
    td.usage = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
    _plants = [device newTextureWithDescriptor:td];
    NSString *dir = [[path stringByDeletingLastPathComponent] stringByAppendingPathComponent:@"plants"];
    std::vector<uint8_t> px(size_t(PW) * PH * 4);
    for (int li = 0; li < NP; li++) {
      std::fill(px.begin(), px.end(), 0);   // (a missing picture is simply invisible)
      NSURL *url = [NSURL fileURLWithPath:[dir stringByAppendingPathComponent:[NSString stringWithFormat:@"%s.png", PLANTS[li].file]]];
      CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)url, NULL);
      CGImageRef img = src ? CGImageSourceCreateImageAtIndex(src, 0, NULL) : NULL;
      CFDataRef raw = img ? CGDataProviderCopyData(CGImageGetDataProvider(img)) : NULL;
      // the file's own bytes are used, not a redrawn copy: the colour stored under the transparent edge must survive
      if (raw && CGImageGetWidth(img) == size_t(PW) * 2 && CGImageGetHeight(img) == size_t(PH) * 2 && CGImageGetBitsPerPixel(img) == 32 && size_t(CFDataGetLength(raw)) >= CGImageGetBytesPerRow(img) * size_t(PH) * 2) {
        const uint8_t *b = CFDataGetBytePtr(raw); size_t bpr = CGImageGetBytesPerRow(img);
        for (int y = 0; y < PH; y++) for (int x = 0; x < PW * 4; x++) { const uint8_t *q = b + size_t(y) * 2 * bpr + size_t(x / 4) * 8 + x % 4; px[size_t(y) * PW * 4 + x] = uint8_t((q[0] + q[4] + q[bpr] + q[bpr + 4] + 2) / 4); }   // stored at half size (cards are only seen from 66 m on)
      } else NSLog(@"plant picture missing or unreadable: %@", url.path);
      if (raw) CFRelease(raw); if (img) CGImageRelease(img); if (src) CFRelease(src);
      [_plants replaceRegion:MTLRegionMake2D(0, 0, PW, PH) mipmapLevel:0 slice:NSUInteger(li) withBytes:px.data() bytesPerRow:PW * 4 bytesPerImage:0];
    }
    id<MTLCommandBuffer> cb = [_queue commandBuffer];
    id<MTLBlitCommandEncoder> blit = [cb blitCommandEncoder];
    [blit generateMipmapsForTexture:_plants];
    [blit endEncoding];
    [cb commit];
  }
  // pictures for the packed models (trees, shrubs, street furniture) → one array; a layer per picture, in the order the scene lists them
  {
    const int MN = 1024, NL = int(std::max<size_t>(1, scene.modelTex.size()));
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm_sRGB width:MN height:MN mipmapped:YES];
    td.textureType = MTLTextureType2DArray; td.arrayLength = NL; td.usage = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
    _models = [device newTextureWithDescriptor:td];
    NSString *dir = [[path stringByDeletingLastPathComponent] stringByAppendingPathComponent:@"models"];
    id<MTLTexture> M = _models; const Scene *sc = &scene;
    dispatch_apply(scene.modelTex.size(), dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^(size_t li) {
      std::vector<uint8_t> px(size_t(MN) * MN * 4, 0);
      NSURL *url = [NSURL fileURLWithPath:[dir stringByAppendingPathComponent:[NSString stringWithUTF8String:sc->modelTex[li].c_str()]]];
      CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)url, NULL);
      CGImageRef img = src ? CGImageSourceCreateImageAtIndex(src, 0, NULL) : NULL;
      CFDataRef raw = img ? CGDataProviderCopyData(CGImageGetDataProvider(img)) : NULL;
      // the file's own bytes, not a redrawn copy: the colour under transparent texels must survive. Smaller pictures are repeated up to size.
      size_t w = img ? CGImageGetWidth(img) : 0, h = img ? CGImageGetHeight(img) : 0, bpp = img ? CGImageGetBitsPerPixel(img) / 8 : 0;
      if (raw && w > 0 && h > 0 && (bpp == 4 || bpp == 3) && size_t(CFDataGetLength(raw)) >= CGImageGetBytesPerRow(img) * (h - 1) + w * bpp) {
        const uint8_t *b = CFDataGetBytePtr(raw); size_t bpr = CGImageGetBytesPerRow(img);
        for (int y = 0; y < MN; y++) for (int x = 0; x < MN; x++) {
          const uint8_t *q = b + (size_t(y) * h / MN) * bpr + (size_t(x) * w / MN) * bpp; uint8_t *o = &px[(size_t(y) * MN + x) * 4];
          o[0] = q[0]; o[1] = q[1]; o[2] = q[2]; o[3] = bpp == 4 ? q[3] : 255;
        }
      } else NSLog(@"model picture missing or unreadable: %@", url.path);
      if (raw) CFRelease(raw); if (img) CGImageRelease(img); if (src) CFRelease(src);
      [M replaceRegion:MTLRegionMake2D(0, 0, MN, MN) mipmapLevel:0 slice:li withBytes:px.data() bytesPerRow:MN * 4 bytesPerImage:0];
    });
    id<MTLCommandBuffer> cb = [_queue commandBuffer];
    id<MTLBlitCommandEncoder> blit = [cb blitCommandEncoder];
    [blit generateMipmapsForTexture:_models];
    [blit endEncoding];
    [cb commit];
  }
  // the material library → two arrays: colour, and normal xy + roughness + (ambient occlusion | metal flag). Decoded on every core at once.
  {
    const int AN = 1024, NN = 512, NM = M_COUNT;
    MTLTextureDescriptor *ta = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm_sRGB width:AN height:AN mipmapped:YES];
    ta.textureType = MTLTextureType2DArray; ta.arrayLength = NM; ta.usage = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
    MTLTextureDescriptor *tn = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm width:NN height:NN mipmapped:YES];
    tn.textureType = MTLTextureType2DArray; tn.arrayLength = NM; tn.usage = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
    _matA = [device newTextureWithDescriptor:ta]; _matN = [device newTextureWithDescriptor:tn];
    NSString *dir = [[path stringByDeletingLastPathComponent] stringByAppendingPathComponent:@"materials"];
    id<MTLTexture> A = _matA, Nt = _matN;
    dispatch_apply(size_t(NM), dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^(size_t li) {
      auto load = [&](const char *suffix, int n, std::vector<uint8_t> &px) {
        px.assign(size_t(n) * n * 4, 128);
        NSURL *url = [NSURL fileURLWithPath:[dir stringByAppendingPathComponent:[NSString stringWithFormat:@"%s_%s.jpg", MATLIB[li].file, suffix]]];
        CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)url, NULL);
        CGImageRef img = src ? CGImageSourceCreateImageAtIndex(src, 0, NULL) : NULL;
        if (img) {
          CGColorSpaceRef cs = CGColorSpaceCreateDeviceRGB();
          CGContextRef ctx = CGBitmapContextCreate(px.data(), n, n, 8, n * 4, cs, kCGImageAlphaNoneSkipLast);
          CGContextSetInterpolationQuality(ctx, kCGInterpolationHigh);
          CGContextDrawImage(ctx, CGRectMake(0, 0, n, n), img);
          CGContextRelease(ctx); CGColorSpaceRelease(cs); CGImageRelease(img);
        } else NSLog(@"material missing: %@", url.path);
        if (src) CFRelease(src);
        return img != NULL;
      };
      std::vector<uint8_t> a, n, arm;
      load("a", AN, a); load("n", NN, n); bool hasArm = load("arm", NN, arm);
      for (size_t i = 0; i < n.size(); i += 4) {
        uint8_t ao = hasArm ? arm[i] : 255, ro = hasArm ? arm[i + 1] : 200, me = hasArm ? arm[i + 2] : 0;
        n[i + 2] = ro; n[i + 3] = uint8_t(ao / 2 * 254 / 255 + (me > 127 ? 128 : 0));
      }
      [A replaceRegion:MTLRegionMake2D(0, 0, AN, AN) mipmapLevel:0 slice:li withBytes:a.data() bytesPerRow:AN * 4 bytesPerImage:0];
      [Nt replaceRegion:MTLRegionMake2D(0, 0, NN, NN) mipmapLevel:0 slice:li withBytes:n.data() bytesPerRow:NN * 4 bytesPerImage:0];
    });
    id<MTLCommandBuffer> cb = [_queue commandBuffer];
    id<MTLBlitCommandEncoder> blit = [cb blitCommandEncoder];
    [blit generateMipmapsForTexture:_matA]; [blit generateMipmapsForTexture:_matN];
    [blit endEncoding];
    [cb commit];
  }
  // photo textures → one array, each layer rescaled to a mean luminance of 0.5 (linear)
  {
    const int PN = 1024;
    NSArray<NSString *> *names = @[@"asphalt_02", @"concrete_pavers", @"grey_plaster_02", @"japanese_cedar_planks", @"grey_roof_tiles", @"japanese_stone_wall", @"gravel",
                                    @"car_carbon", @"car_rubber", @"car_metal", @"car_leather", @"car_scratches", @"car_imperfections"];   // (the car_ layers: ambientCG, CC0)
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm_sRGB width:PN height:PN mipmapped:YES];
    td.textureType = MTLTextureType2DArray; td.arrayLength = names.count;
    td.usage = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
    _photos = [device newTextureWithDescriptor:td];
    NSString *dir = [[path stringByDeletingLastPathComponent] stringByAppendingPathComponent:@"textures"];
    std::vector<uint8_t> px(size_t(PN) * PN * 4);
    float lut[256];
    for (int i = 0; i < 256; i++) lut[i] = powf(i / 255.f, 2.2f);
    CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    for (NSUInteger li = 0; li < names.count; li++) {
      std::fill(px.begin(), px.end(), 186);   // mid grey when a file is missing
      NSURL *url = [NSURL fileURLWithPath:[dir stringByAppendingPathComponent:[names[li] stringByAppendingString:@".jpg"]]];
      CGImageSourceRef src = CGImageSourceCreateWithURL((__bridge CFURLRef)url, NULL);
      CGImageRef img = src ? CGImageSourceCreateImageAtIndex(src, 0, NULL) : NULL;
      if (img) {
        CGContextRef ctx = CGBitmapContextCreate(px.data(), PN, PN, 8, PN * 4, cs, kCGImageAlphaNoneSkipLast);
        CGContextDrawImage(ctx, CGRectMake(0, 0, PN, PN), img);
        CGContextRelease(ctx);
        double sum = 0;
        for (size_t i = 0; i < px.size(); i += 4) sum += 0.2126 * lut[px[i]] + 0.7152 * lut[px[i + 1]] + 0.0722 * lut[px[i + 2]];
        float k = 0.5f / std::max(0.02f, float(sum / (double(PN) * PN)));
        if (li >= 11) k = 1;   // scratch and smear masks are used as they are, not as brightness detail
        uint8_t enc[256];
        for (int i = 0; i < 256; i++) enc[i] = uint8_t(std::min(255.f, powf(std::min(1.f, lut[i] * k), 1 / 2.2f) * 255.f + 0.5f));
        for (size_t i = 0; i < px.size(); i += 4) { px[i] = enc[px[i]]; px[i + 1] = enc[px[i + 1]]; px[i + 2] = enc[px[i + 2]]; }
        CGImageRelease(img);
      } else NSLog(@"texture missing: %@", url.path);
      if (src) CFRelease(src);
      [_photos replaceRegion:MTLRegionMake2D(0, 0, PN, PN) mipmapLevel:0 slice:li withBytes:px.data() bytesPerRow:PN * 4 bytesPerImage:0];
    }
    CGColorSpaceRelease(cs);
    id<MTLCommandBuffer> cb = [_queue commandBuffer];
    id<MTLBlitCommandEncoder> blit = [cb blitCommandEncoder];
    [blit generateMipmapsForTexture:_photos];
    [blit endEncoding];
    [cb commit];
  }

  // sign atlas
  if (scene.atlasSize > 0) {
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm_sRGB width:scene.atlasSize height:scene.atlasSize mipmapped:YES];
    td.usage = MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
    _atlas = [device newTextureWithDescriptor:td];
    [_atlas replaceRegion:MTLRegionMake2D(0, 0, scene.atlasSize, scene.atlasSize) mipmapLevel:0 withBytes:scene.atlas.data() bytesPerRow:scene.atlasSize * 4];
    id<MTLCommandBuffer> cb = [_queue commandBuffer];
    id<MTLBlitCommandEncoder> blit = [cb blitCommandEncoder];
    [blit generateMipmapsForTexture:_atlas];
    [blit endEncoding];
    [cb commit];
  }

  // ---- light grid ----
  _lightCount = scene.lights.size();
  _gridX0 = scene.x0; _gridZ0 = scene.z0;
  _gridNX = std::max(1, int(ceilf((scene.x1 - scene.x0) / CELL)));
  _gridNZ = std::max(1, int(ceilf((scene.z1 - scene.z0) / CELL)));
  std::vector<std::vector<uint32_t>> cells(size_t(_gridNX) * _gridNZ);
  for (uint32_t li = 0; li < scene.lights.size(); li++) {
    simd_float4 pr = scene.lights[li].posRadius;
    int cx0 = std::max(0, int((pr.x - pr.w - _gridX0) / CELL)), cx1 = std::min(_gridNX - 1, int((pr.x + pr.w - _gridX0) / CELL));
    int cz0 = std::max(0, int((pr.z - pr.w - _gridZ0) / CELL)), cz1 = std::min(_gridNZ - 1, int((pr.z + pr.w - _gridZ0) / CELL));
    for (int cz = cz0; cz <= cz1; cz++) for (int cx = cx0; cx <= cx1; cx++) {
      float qx = std::clamp(pr.x, _gridX0 + cx * CELL, _gridX0 + (cx + 1) * CELL), qz = std::clamp(pr.z, _gridZ0 + cz * CELL, _gridZ0 + (cz + 1) * CELL);
      if ((qx - pr.x) * (qx - pr.x) + (qz - pr.z) * (qz - pr.z) <= pr.w * pr.w) cells[size_t(cz) * _gridNX + cx].push_back(li);
    }
  }
  std::vector<uint32_t> cellData(cells.size() * 2), flat;
  size_t worst = 0;
  for (size_t i = 0; i < cells.size(); i++) {
    cellData[i * 2] = uint32_t(flat.size());
    cellData[i * 2 + 1] = uint32_t(cells[i].size());
    worst = std::max(worst, cells[i].size());
    flat.insert(flat.end(), cells[i].begin(), cells[i].end());
  }
  if (flat.empty()) flat.push_back(0);
  std::vector<Light> lights = scene.lights;
  if (lights.empty()) lights.push_back({});
  _lightBuf = [device newBufferWithBytes:lights.data() length:lights.size() * sizeof(Light) options:MTLResourceStorageModeShared];
  _cellBuf = [device newBufferWithBytes:cellData.data() length:cellData.size() * sizeof(uint32_t) options:MTLResourceStorageModeShared];
  _lightIdxBuf = [device newBufferWithBytes:flat.data() length:flat.size() * sizeof(uint32_t) options:MTLResourceStorageModeShared];

  // ---- ray tracing: one bottom-level structure per mesh, a small top-level one rebuilt every frame ----
  [self addBLAS:_staticRT];
  for (auto &c : scene.cars) { [self addBLAS:c.body]; [self addBLAS:c.wheel]; }
  for (auto &c : scene.npcCars) { [self addBLAS:c.body]; [self addBLAS:c.wheel]; }
  if (scene.trainCar.count) [self addBLAS:scene.trainCar];
  for (auto &r : scene.extraRT) [self addBLAS:r];
  for (auto &r : scene.rtExtra) [self addBLAS:r];
  NSMutableArray *arr = [NSMutableArray array];
  for (auto &b : _blas) [arr addObject:b];
  _blasArray = arr;
  MTLInstanceAccelerationStructureDescriptor *td = [MTLInstanceAccelerationStructureDescriptor descriptor];
  td.instancedAccelerationStructures = _blasArray;
  td.instanceCount = MAX_RT_INSTANCES;
  MTLAccelerationStructureSizes sz = [device accelerationStructureSizesWithDescriptor:td];
  _tlas = [device newAccelerationStructureWithSize:sz.accelerationStructureSize];
  _tlasScratch = [device newBufferWithLength:sz.buildScratchBufferSize options:MTLResourceStorageModePrivate];
  NSLog(@"light grid %dx%d, %zu lights (busiest cell %zu), %zu ray-tracing meshes", _gridNX, _gridNZ, scene.lights.size(), worst, _blas.size());
  return self;
}

- (id<MTLTexture>)tex:(MTLPixelFormat)fmt w:(NSUInteger)w h:(NSUInteger)h {
  MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:fmt width:MAX(1, w) height:MAX(1, h) mipmapped:NO];
  d.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
  d.storageMode = MTLStorageModePrivate;
  return [_device newTextureWithDescriptor:d];
}

- (void)resizeOutput:(CGSize)size {
  bool want = _upscale && [MTLFXTemporalScalerDescriptor supportsDevice:_device];
  // keep the internal resolution near 1 megapixel so the frame stays inside the 60 fps budget on big displays
  float scale = want ? std::max(0.5f, std::min(_renderScale, sqrtf(_pixelBudget / float(size.width * size.height)))) : 1.f;
  if (_fullRes) scale = 1.f;   // photo mode: every pixel of the picture is rendered
  CGSize rs = CGSizeMake(std::max(64.0, round(size.width * scale)), std::max(64.0, round(size.height * scale)));
  if (CGSizeEqualToSize(size, _outSize) && CGSizeEqualToSize(rs, _renderSize) && (want == (_scaler != nil))) return;
  _outSize = size; _renderSize = rs;
  NSUInteger W = (NSUInteger)rs.width, H = (NSUInteger)rs.height, OW = (NSUInteger)size.width, OH = (NSUInteger)size.height;
  _gAlbedo = [self tex:MTLPixelFormatRGBA8Unorm w:W h:H];
  _gNormal = [self tex:MTLPixelFormatRGBA16Float w:W h:H];
  _gEmissive = [self tex:MTLPixelFormatRGBA16Float w:W h:H];
  _gMotion = [self tex:MTLPixelFormatRG16Float w:W h:H];
  _gDepth = [self tex:MTLPixelFormatDepth32Float w:W h:H];
  _hdr = [self tex:MTLPixelFormatRGBA16Float w:W h:H];
  for (int i = 0; i < BLOOM_LEVELS; i++) _bloom[i] = [self tex:MTLPixelFormatRGBA16Float w:OW >> (i + 1) h:OH >> (i + 1)];
  _scaler = nil; _upscaled = nil;
  if (want) {
    MTLFXTemporalScalerDescriptor *sd = [MTLFXTemporalScalerDescriptor new];
    sd.inputWidth = W; sd.inputHeight = H; sd.outputWidth = OW; sd.outputHeight = OH;
    sd.colorTextureFormat = MTLPixelFormatRGBA16Float; sd.depthTextureFormat = MTLPixelFormatDepth32Float;
    sd.motionTextureFormat = MTLPixelFormatRG16Float; sd.outputTextureFormat = MTLPixelFormatRGBA16Float;
    _scaler = [sd newTemporalScalerWithDevice:_device];
    if (_scaler) {
      MTLTextureDescriptor *d = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA16Float width:OW height:OH mipmapped:NO];
      d.usage = _scaler.outputTextureUsage | MTLTextureUsageShaderRead;
      d.storageMode = MTLStorageModePrivate;
      _upscaled = [_device newTextureWithDescriptor:d];
      _scaler.motionVectorScaleX = float(W); _scaler.motionVectorScaleY = float(H);
      _scaler.depthReversed = NO;
    } else { _upscale = NO; _outSize = CGSizeZero; [self resizeOutput:size]; return; }   // no scaler on this machine: stop asking for one every frame
  }
  _resetHistory = YES;
}

- (void)fullscreen:(id<MTLCommandBuffer>)cb pso:(id<MTLRenderPipelineState>)pso target:(id<MTLTexture>)target load:(BOOL)load setup:(void (^)(id<MTLRenderCommandEncoder>))setup {
  MTLRenderPassDescriptor *p = [MTLRenderPassDescriptor new];
  p.colorAttachments[0].texture = target;
  p.colorAttachments[0].loadAction = load ? MTLLoadActionLoad : MTLLoadActionDontCare;
  p.colorAttachments[0].storeAction = MTLStoreActionStore;
  id<MTLRenderCommandEncoder> e = [cb renderCommandEncoderWithDescriptor:p];
  [e setRenderPipelineState:pso];
  setup(e);
  [e drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
  [e endEncoding];
}

- (void)renderTo:(id<MTLTexture>)target frame:(const FrameData &)frame time:(float)t drawable:(id<MTLDrawable>)drawable wait:(BOOL)wait {
  // adaptive resolution: the internal picture shrinks until the GPU has headroom inside a 60 fps frame, and grows back when it can.
  // Checked at camera cuts, and every six seconds on a long drive with none.
  _gpuAccum += _lastGPUms; _gpuFrames++;
  if (_fullRes) { _gpuAccum = 0; _gpuFrames = 0; }   // (a photograph's frame time says nothing about the drive)
  if ((frame.cut && _gpuFrames > 180) || _gpuFrames > 360) {
    double avg = _gpuAccum / _gpuFrames;
    if (avg > 11.0) _pixelBudget *= float(fmax(0.75, 10.0 / avg));
    else if (avg < 7.5) _pixelBudget *= 1.10f;
    _pixelBudget = fminf(1.05e6f, fmaxf(0.4e6f, _pixelBudget));
    _gpuAccum = 0; _gpuFrames = 0;
  }
  [self resizeOutput:CGSizeMake(target.width, target.height)];
  float RW = float(_renderSize.width), RH = float(_renderSize.height);
  if (frame.cut) _resetHistory = YES;

  // ---- camera ----
  const Camera &cam = frame.cam;
  simd_float3 fwd = simd_normalize(cam.target - cam.pos), wup = simd_make_float3(0, 1, 0);
  simd_float3 right = simd_normalize(simd_cross(fwd, wup));
  simd_float3 up = wup * cosf(cam.roll) + right * sinf(cam.roll);
  simd_float4x4 view = lookAtRH(cam.pos, cam.target, up);
  simd_float4x4 proj = perspectiveRH(cam.fovY * float(M_PI) / 180.f, RW / RH, 0.1f, 6000.f);
  simd_float4x4 vpNoJ = simd_mul(proj, view);
  float jx = 0, jy = 0;
  if (_scaler) { int k = (_frame % 8) + 1; jx = halton(k, 2) - 0.5f; jy = halton(k, 3) - 0.5f; }
  if (_stillJitter >= 0) { jx = halton(_stillJitter + 1, 2) - 0.5f; jy = halton(_stillJitter + 1, 3) - 0.5f; }   // a photograph is many frames, each nudged within the pixel, averaged
  simd_float4x4 J = matrix_identity_float4x4;
  J.columns[3] = simd_make_float4(2.f * jx / RW, -2.f * jy / RH, 0, 1);
  Uniforms u;
  u.viewProj = simd_mul(J, vpNoJ);
  u.viewProjNoJ = vpNoJ;
  u.prevViewProj = _resetHistory ? vpNoJ : _prevViewProj;
  if (_pan) u.prevViewProj = simd_mul(proj, lookAtRH(cam.pos - _panShift, cam.target - _panShift, up));
  u.invViewProj = simd_inverse(u.viewProj);
  u.camPos = simd_make_float4(cam.pos.x, cam.pos.y, cam.pos.z, t);
  envUniforms(frame.env, t, u.moonDir, u.env);   // key light (sun or moon), wetness, sky, fog and season
  u.grid = simd_make_float4(_gridX0, _gridZ0, CELL, 0.85f * (getenv("NS_EXPOSURE") ? float(atof(getenv("NS_EXPOSURE"))) : 1.f));
  int ns = int(std::min<size_t>(8, frame.spots.size()));
  u.gridDim = simd_make_float4(float(_gridNX), float(_gridNZ), float(MAX_PER_CELL), float(ns));
  u.screen = simd_make_float4(RW, RH, float(_frame % 1024), _rayTracing ? 1.f : 0.f);
  for (int i = 0; i < 8; i++) u.spots[i] = i < ns ? frame.spots[size_t(i)] : Spot{};
  static const bool noDof = getenv("NS_NODOF") != nullptr, noMb = getenv("NS_NOMB") != nullptr;
  u.lens = simd_make_float4(std::max(cam.focus, 0.5f), noDof || cam.focus <= 0 ? 0.f : cam.blur, noMb || (_resetHistory && _stillJitter < 0) ? 0.f : _shutter, 0);
  u.grade = _grade; u.grade2 = _grade2;
  id<MTLBuffer> ub = [_device newBufferWithBytes:&u length:sizeof(u) options:MTLResourceStorageModeShared];

  // ---- per-frame instances (slot 0 = identity for the static scene) ----
  std::vector<InstanceData> inst = frame.inst;
  if (inst.empty()) inst.push_back({matrix_identity_float4x4, matrix_identity_float4x4, simd_make_float4(1, 1, 1, 1)});
  id<MTLBuffer> instBuf = [_device newBufferWithBytes:inst.data() length:inst.size() * sizeof(InstanceData) options:MTLResourceStorageModeShared];

  id<MTLCommandBuffer> cb = [_queue commandBuffer];

  // ---- top-level acceleration structure: static town + every moving car part ----
  std::vector<MTLAccelerationStructureInstanceDescriptor> ids;
  std::vector<RTInst> rti;
  auto addInst = [&](uint32_t blas, uint32_t firstIndex, uint32_t slot) {
    static const int cap = getenv("NS_RTCAP") ? std::max(1, std::min(atoi(getenv("NS_RTCAP")), int(MAX_RT_INSTANCES))) : MAX_RT_INSTANCES;
    if (int(ids.size()) >= cap) return;
    MTLAccelerationStructureInstanceDescriptor d = {};
    const simd_float4x4 &m = inst[slot].model;
    for (int c = 0; c < 4; c++) d.transformationMatrix.columns[c] = MTLPackedFloat3Make(m.columns[c].x, m.columns[c].y, m.columns[c].z);
    d.options = MTLAccelerationStructureInstanceOptionOpaque | MTLAccelerationStructureInstanceOptionDisableTriangleCulling;
    d.mask = 0xFF; d.accelerationStructureIndex = blas;
    ids.push_back(d);
    rti.push_back({firstIndex, slot});
  };
  addInst(0, _staticRT.first, 0);
  for (auto &dr : frame.draws) {
    if (!dr.rt) continue;
    auto it = _blasForRange.find(dr.range.first);
    if (it == _blasForRange.end()) continue;
    for (uint32_t k = 0; k < dr.instanceCount; k++) addInst(it->second, dr.range.first, dr.firstInstance + k);
  }
  id<MTLBuffer> idBuf = [_device newBufferWithBytes:ids.data() length:ids.size() * sizeof(ids[0]) options:MTLResourceStorageModeShared];
  id<MTLBuffer> rtiBuf = [_device newBufferWithBytes:rti.data() length:rti.size() * sizeof(RTInst) options:MTLResourceStorageModeShared];
  MTLInstanceAccelerationStructureDescriptor *td = [MTLInstanceAccelerationStructureDescriptor descriptor];
  td.instancedAccelerationStructures = _blasArray;
  td.instanceCount = ids.size();
  td.instanceDescriptorBuffer = idBuf;
  id<MTLAccelerationStructureCommandEncoder> ae = [cb accelerationStructureCommandEncoder];
  [ae buildAccelerationStructure:_tlas descriptor:td scratchBuffer:_tlasScratch scratchBufferOffset:0];
  [ae endEncoding];

  // ---- pass 1: G-buffer ----
  MTLRenderPassDescriptor *gp = [MTLRenderPassDescriptor new];
  id<MTLTexture> gts[4] = {_gAlbedo, _gNormal, _gEmissive, _gMotion};
  for (int i = 0; i < 4; i++) {
    gp.colorAttachments[i].texture = gts[i];
    gp.colorAttachments[i].loadAction = MTLLoadActionClear;
    gp.colorAttachments[i].storeAction = MTLStoreActionStore;
    gp.colorAttachments[i].clearColor = MTLClearColorMake(0, 0, 0, 0);
  }
  gp.depthAttachment.texture = _gDepth;
  gp.depthAttachment.loadAction = MTLLoadActionClear;
  gp.depthAttachment.storeAction = MTLStoreActionStore;
  gp.depthAttachment.clearDepth = 1.0;
  id<MTLRenderCommandEncoder> ge = [cb renderCommandEncoderWithDescriptor:gp];
  [ge setRenderPipelineState:_gbufferPSO];
  [ge setDepthStencilState:_depthState];
  [ge setCullMode:MTLCullModeNone];
  [ge setVertexBuffer:_vb offset:0 atIndex:0];
  [ge setVertexBuffer:ub offset:0 atIndex:1];
  [ge setVertexBuffer:instBuf offset:0 atIndex:2];
  [ge setFragmentBuffer:ub offset:0 atIndex:1];
  [ge setFragmentTexture:_atlas atIndex:0];
  [ge setFragmentTexture:_photos atIndex:1];
  [ge setFragmentTexture:_plants atIndex:2];
  [ge setFragmentTexture:_matA atIndex:3];
  [ge setFragmentTexture:_matN atIndex:4];
  [ge setFragmentTexture:_models atIndex:5];
  for (auto &tl : _tiles) {   // only the squares of town inside the view, and near enough to show through the haze
    simd_float3 c = simd_clamp(cam.pos, tl.lo, tl.hi);
    static const float farCull = getenv("NS_FAR") ? float(atof(getenv("NS_FAR"))) : 750.f, nearCull = getenv("NS_NEAR") ? float(atof(getenv("NS_NEAR"))) : 230.f;
    if (!tl.backdrop && simd_distance(c, cam.pos) > (tl.detail ? nearCull : farCull)) continue;
    int out[5] = {0, 0, 0, 0, 0};
    for (int k = 0; k < 8; k++) {
      simd_float4 q = simd_mul(vpNoJ, simd_make_float4(k & 1 ? tl.hi.x : tl.lo.x, k & 2 ? tl.hi.y : tl.lo.y, k & 4 ? tl.hi.z : tl.lo.z, 1));
      out[0] += q.x < -q.w; out[1] += q.x > q.w; out[2] += q.y < -q.w; out[3] += q.y > q.w; out[4] += q.w < 0;
    }
    if (out[0] == 8 || out[1] == 8 || out[2] == 8 || out[3] == 8 || out[4] == 8) continue;
    [ge drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:tl.count indexType:MTLIndexTypeUInt32 indexBuffer:_ib indexBufferOffset:tl.first * sizeof(uint32_t)];
  }
  for (auto &dr : frame.draws) {
    if (!dr.instanceCount || !dr.range.count) continue;
    [ge drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:dr.range.count indexType:MTLIndexTypeUInt32 indexBuffer:_ib indexBufferOffset:dr.range.first * sizeof(uint32_t)
                instanceCount:dr.instanceCount baseVertex:0 baseInstance:dr.firstInstance];
  }
  if (!frame.dynVerts.empty() && !frame.dynDraws.empty()) {   // people: this frame's skinned vertices, drawn with the same shaders (their indices sit in the static buffer)
    id<MTLBuffer> dv = [_device newBufferWithBytes:frame.dynVerts.data() length:frame.dynVerts.size() * sizeof(Vertex) options:MTLResourceStorageModeShared];
    [ge setVertexBuffer:dv offset:0 atIndex:0];
    for (auto &dr : frame.dynDraws) [ge drawIndexedPrimitives:MTLPrimitiveTypeTriangle indexCount:dr.range.count indexType:MTLIndexTypeUInt32 indexBuffer:_ib indexBufferOffset:dr.range.first * sizeof(uint32_t) instanceCount:1 baseVertex:dr.baseVertex baseInstance:dr.inst];
  }
  [ge endEncoding];

  // ---- pass 2: lighting (clustered lights + ray-traced shadows and reflections) ----
  [self fullscreen:cb pso:_lightingPSO target:_hdr load:NO setup:^(id<MTLRenderCommandEncoder> le) {
    [le setFragmentBuffer:ub offset:0 atIndex:0];
    [le setFragmentBuffer:self->_lightBuf offset:0 atIndex:1];
    [le setFragmentBuffer:self->_cellBuf offset:0 atIndex:2];
    [le setFragmentBuffer:self->_lightIdxBuf offset:0 atIndex:3];
    [le setFragmentBuffer:self->_vb offset:0 atIndex:4];
    [le setFragmentBuffer:self->_ib offset:0 atIndex:5];
    [le setFragmentBuffer:rtiBuf offset:0 atIndex:6];
    [le setFragmentBuffer:instBuf offset:0 atIndex:7];
    [le setFragmentAccelerationStructure:self->_tlas atBufferIndex:8];
    for (id<MTLAccelerationStructure> b in self->_blasArray) [le useResource:b usage:MTLResourceUsageRead stages:MTLRenderStageFragment];
    [le setFragmentTexture:self->_gAlbedo atIndex:0];
    [le setFragmentTexture:self->_gNormal atIndex:1];
    [le setFragmentTexture:self->_gEmissive atIndex:2];
    [le setFragmentTexture:self->_gDepth atIndex:3];
    [le setFragmentTexture:self->_atlas atIndex:4];
    [le setFragmentTexture:self->_photos atIndex:5];
    [le setFragmentTexture:self->_matA atIndex:6];
    [le setFragmentTexture:self->_matN atIndex:7];
  }];

  // ---- sprites: smoke, petals, rain, exhaust flames, light halos ----
  if (!frame.particles.empty()) {
    id<MTLBuffer> pb = [_device newBufferWithBytes:frame.particles.data() length:frame.particles.size() * sizeof(PVert) options:MTLResourceStorageModeShared];
    MTLRenderPassDescriptor *pp = [MTLRenderPassDescriptor new];
    pp.colorAttachments[0].texture = _hdr; pp.colorAttachments[0].loadAction = MTLLoadActionLoad; pp.colorAttachments[0].storeAction = MTLStoreActionStore;
    pp.depthAttachment.texture = _gDepth; pp.depthAttachment.loadAction = MTLLoadActionLoad; pp.depthAttachment.storeAction = MTLStoreActionStore;
    id<MTLRenderCommandEncoder> pe = [cb renderCommandEncoderWithDescriptor:pp];
    [pe setRenderPipelineState:_particlePSO];
    [pe setDepthStencilState:_depthReadState];
    [pe setVertexBuffer:ub offset:0 atIndex:0];
    [pe setVertexBuffer:pb offset:0 atIndex:1];
    [pe drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:frame.particles.size()];
    [pe endEncoding];
  }

  // ---- MetalFX temporal upscale (also the anti-aliasing and the reflection denoiser) ----
  id<MTLTexture> sceneHDR = _hdr;
  if (_scaler) {
    _scaler.colorTexture = _hdr; _scaler.depthTexture = _gDepth; _scaler.motionTexture = _gMotion; _scaler.outputTexture = _upscaled;
    _scaler.jitterOffsetX = _jitterSign * jx; _scaler.jitterOffsetY = _jitterSign * jy;
    _scaler.reset = _resetHistory;
    [_scaler encodeToCommandBuffer:cb];
    sceneHDR = _upscaled;
  }

  // ---- bloom: threshold + downsample chain, then upsample and add ----
  id<MTLTexture> srcTex = sceneHDR;
  for (int i = 0; i < BLOOM_LEVELS; i++) {
    BloomParams bp{simd_make_float4(i == 0 ? 0.6f : 0.f, 1.f, 1.f / float(srcTex.width), 1.f / float(srcTex.height))};
    id<MTLBuffer> bb = [_device newBufferWithBytes:&bp length:sizeof(bp) options:MTLResourceStorageModeShared];
    id<MTLTexture> s = srcTex;
    [self fullscreen:cb pso:_bloomDownPSO target:_bloom[i] load:NO setup:^(id<MTLRenderCommandEncoder> e) { [e setFragmentBuffer:bb offset:0 atIndex:0]; [e setFragmentTexture:s atIndex:0]; }];
    srcTex = _bloom[i];
  }
  for (int i = BLOOM_LEVELS - 1; i > 0; i--) {
    id<MTLTexture> s = _bloom[i];
    BloomParams bp{simd_make_float4(0, 0.9f, 1.f / float(s.width), 1.f / float(s.height))};
    id<MTLBuffer> bb = [_device newBufferWithBytes:&bp length:sizeof(bp) options:MTLResourceStorageModeShared];
    [self fullscreen:cb pso:_bloomUpPSO target:_bloom[i - 1] load:YES setup:^(id<MTLRenderCommandEncoder> e) { [e setFragmentBuffer:bb offset:0 atIndex:0]; [e setFragmentTexture:s atIndex:0]; }];
  }

  // ---- tone map to the display ----
  [self fullscreen:cb pso:_postPSO target:target load:NO setup:^(id<MTLRenderCommandEncoder> e) {
    [e setFragmentBuffer:ub offset:0 atIndex:0];
    [e setFragmentTexture:sceneHDR atIndex:0];
    [e setFragmentTexture:self->_bloom[0] atIndex:1];
    [e setFragmentTexture:self->_gMotion atIndex:2];
    [e setFragmentTexture:self->_gDepth atIndex:3];
  }];

  if (drawable) [cb presentDrawable:drawable];
  __weak NSRenderer *weak = self;
  [cb addCompletedHandler:^(id<MTLCommandBuffer> done) {
    NSRenderer *s = weak;
    if (s) s->_lastGPUms = (done.GPUEndTime - done.GPUStartTime) * 1000.0;
    if (done.error) NSLog(@"GPU error: %@", done.error);
  }];
  [cb commit];
  if (wait) [cb waitUntilCompleted];
  _prevViewProj = vpNoJ;
  _resetHistory = NO;
  _frame++;
}
@end
