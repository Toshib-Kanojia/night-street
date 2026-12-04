// Japanese shop-sign atlas, drawn with CoreText into one RGBA texture.
// All shop names are invented.
#import <CoreText/CoreText.h>
#import <CoreGraphics/CoreGraphics.h>
#import <Foundation/Foundation.h>
#include "meshbuild.h"

using namespace mb;

static CGColorRef rgb(uint32_t h) {
  CGFloat c[4] = {((h >> 16) & 255) / 255.0, ((h >> 8) & 255) / 255.0, (h & 255) / 255.0, 1};
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGColorRef col = CGColorCreate(cs, c);
  CGColorSpaceRelease(cs);
  return col;
}

static void drawText(CGContextRef ctx, NSString *text, CTFontRef font, CGColorRef color, CGFloat cx, CGFloat cy) {
  NSDictionary *attrs = @{(__bridge id)kCTFontAttributeName : (__bridge id)font, (__bridge id)kCTForegroundColorAttributeName : (__bridge id)color};
  NSAttributedString *as = [[NSAttributedString alloc] initWithString:text attributes:attrs];
  CTLineRef line = CTLineCreateWithAttributedString((__bridge CFAttributedStringRef)as);
  CGFloat ascent, descent, leading;
  double w = CTLineGetTypographicBounds(line, &ascent, &descent, &leading);
  CGContextSetTextPosition(ctx, cx - w / 2, cy - (ascent - descent) / 2);
  CTLineDraw(line, ctx);
  CFRelease(line);
}

void buildSignAtlas(Scene &S) {
  const int N = 4096;
  S.atlasSize = N;
  S.atlas.assign(size_t(N) * N * 4, 0);
  CGColorSpaceRef cs = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
  CGContextRef ctx = CGBitmapContextCreate(S.atlas.data(), N, N, 8, N * 4, cs, kCGImageAlphaPremultipliedLast);
  CGColorSpaceRelease(cs);
  RNG R(4242);

  NSArray<NSString *> *V = @[@"居酒屋", @"焼鳥", @"喫茶", @"薬局", @"寿司", @"うどん", @"旅館", @"銭湯", @"酒", @"たばこ", @"カラオケ", @"タイヤ", @"整備", @"古本", @"食堂", @"鉄板焼", @"中華", @"餃子", @"おでん",
                             @"麻雀", @"写真館", @"理容", @"ラーメン", @"定食", @"焼肉", @"蕎麦", @"甘味", @"質", @"珈琲", @"雀荘",
                             @"歯科", @"内科", @"眼科", @"接骨院", @"学習塾", @"英会話", @"不動産", @"法律事務所", @"会計事務所", @"囲碁将棋", @"ビリヤード", @"ダーツ", @"バー", @"スナック", @"クラブ", @"サウナ",
                             @"美容室", @"ネイル", @"整体", @"占い", @"金券", @"買取", @"時計修理", @"合鍵", @"印鑑", @"クリーニング", @"漫画喫茶", @"ネットカフェ", @"立ち飲み", @"串カツ", @"天ぷら", @"とんかつ",
                             @"カレー", @"牛丼", @"海鮮", @"鰻", @"お好み焼", @"たこ焼", @"もつ鍋", @"しゃぶしゃぶ", @"ホルモン", @"釣具", @"楽器", @"レコード", @"古着", @"模型", @"画廊", @"呉服", @"茶", @"和菓子"];
  // (the first 26 keep their places: the garages ask for some of them by number; then four pachinko halls and four hotels, also asked for by number)
  NSArray<NSString *> *H = @[@"夜の街", @"峠食堂", @"中華そば", @"コインランドリー", @"ゲームコーナー", @"足回り専門", @"タイヤ交換", @"スナック 月", @"純喫茶 星", @"焼肉 炎", @"酒場 灯", @"ホテル 桜",
                             @"パン工房", @"花屋", @"駐車場", @"くすり", @"チューニング", @"整備工場", @"居酒屋 鈴", @"カラオケ 歌", @"本屋", @"八百屋", @"銭湯 松の湯", @"ラーメン 龍", @"弁当", @"たい焼き",
                             @"パチンコ 銀河", @"スロット 王将", @"パーラー 大当り", @"パチンコ 七福", @"ビジネスホテル 港", @"ホテル 月光", @"カプセルホテル", @"ホテル ニュー波浜",
                             @"波浜商事", @"港湾運輸", @"東亜建設", @"丸一不動産", @"波浜信用金庫", @"第一ビル", @"朝日ビルヂング", @"海運会館", @"南口薬局", @"駅前歯科", @"山田内科", @"さくら保育園",
                             @"個別指導 学研塾", @"英会話 スター", @"法律事務所", @"税理士事務所", @"司法書士", @"旅行センター", @"保険の窓口", @"証券", @"レンタカー", @"自転車 輪", @"バイク 風", @"中古車 センター",
                             @"板金塗装", @"車検 整備", @"オイル交換", @"洗車", @"ガラス修理", @"マフラー工房", @"ホイール専門", @"エンジン屋", @"鍵の店", @"靴修理", @"時計 宝石", @"メガネ", @"カメラ 写真",
                             @"電気店", @"金物", @"畳店", @"ふとん", @"呉服 京屋", @"洋品店", @"古着 ナイト", @"レコード 針", @"楽器 響", @"模型 ホビー", @"ゲームセンター", @"ボウリング", @"ビリヤード 球",
                             @"ダーツバー", @"ジャズ喫茶", @"バー 夜霧", @"スナック 蝶", @"クラブ 花", @"居酒屋 大漁", @"炉端 浜", @"海鮮 波", @"寿司 松", @"天ぷら 花", @"とんかつ 勝", @"うなぎ 川", @"蕎麦 更科",
                             @"うどん 讃岐", @"カレー 印度", @"牛丼", @"餃子 王", @"中華 珍", @"焼鳥 鳥よし", @"串カツ 浪花", @"お好み焼 道頓堀", @"たこ焼", @"もつ鍋 博多", @"ホルモン 炎", @"しゃぶしゃぶ",
                             @"喫茶 ルノー", @"珈琲 豆", @"パーラー", @"洋菓子", @"和菓子 松", @"パン 麦", @"米店", @"酒店", @"魚店", @"精肉", @"青果", @"豆腐", @"茶舗", @"漬物", @"釣具 海", @"サウナ 湯",
                             @"コインパーキング", @"月極駐車場", @"貸店舗", @"テナント募集", @"質 丸福", @"金券 ショップ", @"買取 大黒", @"占い 館", @"整体 院", @"美容室 髪", @"理容 バーバー", @"ネイル サロン",
                             @"クリーニング 白", @"銭湯 梅の湯", @"漫画喫茶", @"ネットカフェ", @"カラオケ 館", @"麻雀 東風", @"将棋 道場", @"画廊 青"];
  const uint32_t NEON[] = {0x3fe7ff, 0xff4f8b, 0xffd24a, 0x7cff9b, 0xff7a3d, 0xb98cff, 0x4f8cff, 0x35f0d0, 0xff3d3d, 0xf4f4ff};
  const uint32_t BOX[][2] = {{0xf3efe4, 0xc01818}, {0xffd94a, 0x1a1a1a}, {0xc81e1e, 0xffffff}, {0x1d3f8f, 0xffffff}, {0xf3efe4, 0x1d3f8f}, {0x1a1a1a, 0xffd94a}};

  int x = 0, y = 0, rowH = 0;
  auto alloc = [&](int w, int h, int &ox, int &oy) {
    if (x + w > N) { x = 0; y += rowH + 2; rowH = 0; }
    if (y + h > N) return false;
    ox = x; oy = y; x += w + 2; rowH = std::max(rowH, h);
    return true;
  };
  const uint32_t PLATE[][2] = {{0x0f2d5a, 0xf2f2ee}, {0x1a4a2a, 0xf4e9c8}, {0xf2f2ee, 0x222222}, {0x5a1a5a, 0xffe9f4}, {0xe86a1a, 0xffffff}, {0x1a1a1a, 0xf2f2ee}, {0xd8d2c2, 0x5a1a1a}, {0x0a6a7a, 0xffffff},
                               {0xf6e27a, 0x7a1a1a}, {0x2a2a6a, 0xffd94a}, {0xe8e4dc, 0x0a6a3a}, {0x8a1a3a, 0xffffff}};
  auto style = [&](uint32_t &bg, uint32_t &fg, bool &glow, bool &serif) {
    int st = R.irange(0, 9);
    glow = false; serif = false;
    if (st <= 2) { bg = 0x07070b; fg = R.pick(NEON); glow = true; }
    else if (st == 3) { bg = 0x3a2416; fg = 0xf1e6cf; serif = true; }
    else if (st == 4) { bg = 0xb3121a; fg = 0xfff3dc; serif = true; }
    else if (st <= 6) { int k = R.irange(0, 5); bg = BOX[k][0]; fg = BOX[k][1]; }
    else { int k = R.irange(0, 11); bg = PLATE[k][0]; fg = PLATE[k][1]; serif = R.chance(0.3f); }
  };
  auto cell = [&](NSString *text, bool vertical) {
    NSUInteger len = text.length;
    int w = vertical ? 72 : int(std::max<NSUInteger>(220, std::min<NSUInteger>(512, len * 60 + 40)));
    int h = vertical ? int(std::max<NSUInteger>(160, len * 66 + 30)) : 80;
    int ox, oy;
    if (!alloc(w, h, ox, oy)) return;
    uint32_t bg, fg; bool glow, serif;
    style(bg, fg, glow, serif);
    CGFloat cy0 = N - oy - h;  // CoreGraphics origin is bottom-left
    CGColorRef cbg = rgb(bg), cfg = rgb(fg);
    CGContextSetFillColorWithColor(ctx, cbg);
    CGContextFillRect(ctx, CGRectMake(ox, cy0, w, h));
    CGContextSaveGState(ctx);
    if (glow) CGContextSetShadowWithColor(ctx, CGSizeZero, 10, cfg);
    CGContextSetStrokeColorWithColor(ctx, cfg);
    CGContextSetLineWidth(ctx, 3);
    if (glow || vertical) CGContextStrokeRect(ctx, CGRectMake(ox + 5, cy0 + 5, w - 10, h - 10));
    CGFloat fs = vertical ? 54 : std::min<CGFloat>(56, CGFloat(w - 30) / len);
    CTFontRef font = CTFontCreateWithName(serif ? CFSTR("HiraMinProN-W6") : CFSTR("HiraginoSans-W7"), fs, NULL);
    if (vertical) {
      CGFloat step = CGFloat(h - 30) / len;
      for (NSUInteger i = 0; i < len; i++) {
        NSString *ch = [text substringWithRange:NSMakeRange(i, 1)];
        if ([ch isEqualToString:@"ー"]) ch = @"｜";
        drawText(ctx, ch, font, cfg, ox + w / 2.0, cy0 + h - 15 - step * (i + 0.5));
      }
    } else drawText(ctx, text, font, cfg, ox + w / 2.0, cy0 + h / 2.0);
    CFRelease(font);
    CGContextRestoreGState(ctx);
    CGColorRelease(cbg); CGColorRelease(cfg);
    UVRect r{(ox + 0.5f) / N, (oy + 0.5f) / N, (ox + w - 0.5f) / N, (oy + h - 0.5f) / N, float(w) / h};
    (vertical ? S.vSigns : S.hSigns).push_back(r);
  };
  // ---- car decals: transparent background, invented brands ----
  auto label = [&](NSString *text, uint32_t bg, uint32_t fg, int w, int h, bool boxed, std::vector<UVRect> &into) {
    int ox, oy;
    if (!alloc(w, h, ox, oy)) { fprintf(stderr, "atlas full: %s\n", text.UTF8String); return; }
    CGFloat cy0 = N - oy - h;
    CGColorRef cbg = rgb(bg), cfg = rgb(fg);
    if (boxed) {
      CGPathRef rr = CGPathCreateWithRoundedRect(CGRectMake(ox + 2, cy0 + 2, w - 4, h - 4), 8, 8, NULL);
      CGContextAddPath(ctx, rr); CGContextSetFillColorWithColor(ctx, cbg); CGContextFillPath(ctx);
      CGPathRelease(rr);
    }
    CGFloat fs = std::min<CGFloat>(h * 0.62, CGFloat(w - 20) / (text.length * 0.62));
    CTFontRef font = CTFontCreateWithName(CFSTR("HiraginoSans-W8"), fs, NULL);
    drawText(ctx, text, font, cfg, ox + w / 2.0, cy0 + h / 2.0);
    CFRelease(font);
    CGColorRelease(cbg); CGColorRelease(cfg);
    into.push_back({(ox + 0.5f) / N, (oy + 0.5f) / N, (ox + w - 0.5f) / N, (oy + h - 0.5f) / N, float(w) / h});
  };
  label(@"KAZE WORKS", 0x101010, 0xffd21f, 250, 56, true, S.stickers);
  label(@"峠 CLUB", 0xc8141c, 0xffffff, 190, 56, true, S.stickers);
  label(@"TSUKI RACING", 0xf4f4f0, 0x111111, 270, 56, true, S.stickers);
  label(@"YORU SPEED", 0x1c3fa8, 0xffffff, 250, 56, true, S.stickers);
  label(@"RYUSEI TYRE", 0xffd21f, 0x111111, 260, 56, true, S.stickers);
  label(@"AKARI PLUGS", 0xff5a1a, 0xffffff, 260, 56, true, S.stickers);
  label(@"走り屋 魂", 0x101010, 0xff4f8b, 210, 56, true, S.stickers);
  label(@"NAMI SUSPENSION", 0x0f7a4a, 0xffffff, 330, 56, true, S.stickers);
  label(@"HOSHI BRAKES", 0xb3121a, 0xffe9a0, 270, 56, true, S.stickers);
  label(@"KUMO EXHAUST", 0xe8e8e8, 0xc8141c, 280, 56, true, S.stickers);
  label(@"深夜 PARTS", 0x5a2a8a, 0xffffff, 230, 56, true, S.stickers);
  label(@"HIKARI OIL", 0x18a0c8, 0x111111, 230, 56, true, S.stickers);
  label(@"TSUKI RACING", 0x0a0a0a, 0xffffff, 500, 60, true, S.banners);
  label(@"峠 CLUB ★ 夜走", 0xff4f8b, 0xffffff, 500, 60, true, S.banners);
  label(@"KAZE WORKS", 0xf4f4f0, 0x111111, 500, 60, true, S.banners);
  label(@"YORU SPEED", 0xffd21f, 0x111111, 500, 60, true, S.banners);
  // ---- railway and street signs (rail.cpp, places.cpp): destination board, station name, taxi rank, bus stop, car wash, taxi "vacant" lamp ----
  label(@"各停 港町", 0, 0xffa838, 300, 60, false, S.townSigns);
  label(@"中央駅", 0xf4f4f0, 0x16181c, 240, 60, true, S.townSigns);
  label(@"タクシーのりば", 0x1c4fb0, 0xffffff, 330, 56, true, S.townSigns);
  label(@"バスのりば", 0xf4f4f0, 0x1c6a3a, 270, 56, true, S.townSigns);
  label(@"洗車 CAR WASH", 0x1c5ad0, 0xffffff, 360, 56, true, S.townSigns);
  label(@"空車", 0, 0xff3a2a, 120, 56, false, S.townSigns);
  // ---- number plates in the Japanese layout: office and class above, a kana and the serial below (all invented) ----
  {
    struct PL { NSString *top, *kana, *num; uint32_t bg, fg; };
    const PL P[] = {{@"波浜 330", @"す", @"86-23", 0xf4f4ee, 0x12402a}, {@"波浜 301", @"な", @"·7-77", 0xf4f4ee, 0x12402a}, {@"波浜 530", @"ゆ", @"34-00", 0xf4f4ee, 0x12402a},
                    {@"港南 300", @"ら", @"13-13", 0xf4f4ee, 0x12402a}, {@"波浜 580", @"き", @"·8-10", 0xf2c81a, 0x151515}, {@"波浜 500", @"あ", @"25-74", 0x12402a, 0xf4f4ee},
                    {@"峠 34", @"を", @"·3-34", 0xf4f4ee, 0x12402a}, {@"波浜 302", @"て", @"19-99", 0xf4f4ee, 0x12402a}};
    for (const PL &pl : P) {
      int w = 264, h = 132, ox, oy;
      if (!alloc(w, h, ox, oy)) break;
      CGFloat cy0 = N - oy - h;
      CGColorRef cbg = rgb(pl.bg), cfg = rgb(pl.fg);
      CGPathRef rr = CGPathCreateWithRoundedRect(CGRectMake(ox + 1, cy0 + 1, w - 2, h - 2), 9, 9, NULL);
      CGContextAddPath(ctx, rr); CGContextSetFillColorWithColor(ctx, cbg); CGContextFillPath(ctx);
      CGContextAddPath(ctx, rr); CGContextSetStrokeColorWithColor(ctx, cfg); CGContextSetLineWidth(ctx, 2); CGContextStrokePath(ctx);
      CGPathRelease(rr);
      CTFontRef small = CTFontCreateWithName(CFSTR("HiraginoSans-W6"), 30, NULL), kana = CTFontCreateWithName(CFSTR("HiraginoSans-W6"), 34, NULL), big = CTFontCreateWithName(CFSTR("HiraginoSans-W8"), 70, NULL);
      drawText(ctx, pl.top, small, cfg, ox + w / 2.0, cy0 + h - 26);
      drawText(ctx, pl.kana, kana, cfg, ox + 34, cy0 + 44);
      drawText(ctx, pl.num, big, cfg, ox + w / 2.0 + 24, cy0 + 44);
      CFRelease(small); CFRelease(kana); CFRelease(big); CGColorRelease(cbg); CGColorRelease(cfg);
      S.plates.push_back({(ox + 0.5f) / N, (oy + 0.5f) / N, (ox + w - 0.5f) / N, (oy + h - 0.5f) / N, 2.f});
    }
  }
  for (NSString *num in @[@"07", @"23", @"51", @"12"]) {
    int ox, oy;
    if (!alloc(96, 96, ox, oy)) break;
    CGFloat cy0 = N - oy - 96;
    CGColorRef w = rgb(0xf6f6f2), k = rgb(0x111111);
    CGContextSetFillColorWithColor(ctx, w); CGContextFillEllipseInRect(ctx, CGRectMake(ox + 3, cy0 + 3, 90, 90));
    CTFontRef font = CTFontCreateWithName(CFSTR("HiraginoSans-W8"), 50, NULL);
    drawText(ctx, num, font, k, ox + 48, cy0 + 48);
    CFRelease(font); CGColorRelease(w); CGColorRelease(k);
    S.numbers.push_back({(ox + 0.5f) / N, (oy + 0.5f) / N, (ox + 95.5f) / N, (oy + 95.5f) / N, 1});
  }
  // side graphics: slashes and stripes
  const uint32_t GFX[3][2] = {{0xff4f8b, 0x111111}, {0x111111, 0xf4f4f0}, {0xf4f4f0, 0xffd21f}};
  for (int g = 0; g < 3; g++) {
    int w = 500, h = 90, ox, oy;
    if (!alloc(w, h, ox, oy)) { fprintf(stderr, "atlas full: gfx\n"); break; }
    CGFloat cy0 = N - oy - h;
    CGColorRef a = rgb(GFX[g][0]), b = rgb(GFX[g][1]);
    if (g == 0) {
      for (int i = 0; i < 9; i++) {
        CGFloat x0 = ox + 20 + i * 52, wd = 34 - i * 2.6;
        CGContextSetFillColorWithColor(ctx, i % 3 == 2 ? b : a);
        CGContextMoveToPoint(ctx, x0, cy0 + 4); CGContextAddLineToPoint(ctx, x0 + wd, cy0 + 4);
        CGContextAddLineToPoint(ctx, x0 + wd + 40, cy0 + h - 4); CGContextAddLineToPoint(ctx, x0 + 40, cy0 + h - 4);
        CGContextFillPath(ctx);
      }
    } else {
      for (int k = 0; k < 2; k++) {
        CGContextSetFillColorWithColor(ctx, k ? b : a);
        CGFloat y0 = cy0 + (k ? 14 : 34), th = k ? 12 : 40;
        CGContextMoveToPoint(ctx, ox + 6, y0); CGContextAddLineToPoint(ctx, ox + w - 60, y0);
        CGContextAddLineToPoint(ctx, ox + w - 6, y0 + th); CGContextAddLineToPoint(ctx, ox + 40, y0 + th);
        CGContextFillPath(ctx);
      }
    }
    CGColorRelease(a); CGColorRelease(b);
    S.sideGfx.push_back({(ox + 0.5f) / N, (oy + 0.5f) / N, (ox + w - 0.5f) / N, (oy + h - 0.5f) / N, float(w) / h});
  }
  { std::vector<UVRect> t; label(@"NIGHTGRIP  RS-R", 0, 0xe8e8e8, 420, 44, false, t); if (!t.empty()) S.tireText = t[0]; }
  y += rowH + 2; x = 0; rowH = 0;
  // every name is drawn several times over in different styles, so a street of signs never repeats
  for (int pass = 0; pass < 2; pass++) for (NSString *t in H) cell(t, false);
  for (int pass = 0; pass < 3; pass++) for (NSString *t in V) cell(t, true);
  if (getenv("NS_STATS")) fprintf(stderr, "signs: %zu horizontal, %zu vertical\n", S.hSigns.size(), S.vSigns.size());
  CGContextRelease(ctx);
}
