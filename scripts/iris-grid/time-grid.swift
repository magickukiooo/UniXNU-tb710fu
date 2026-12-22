// SPDX-License-Identifier: BSD-2-Clause-Patent
// Built with only the wallpaper loader and its actor. Never load a login plugin.
import Foundation
import ImageIO
import CoreGraphics
import CryptoKit

@main struct Bench {
    static func main() async throws {
        guard CommandLine.arguments.count == 2 else { exit(2) }
        let url = URL(fileURLWithPath: CommandLine.arguments[1])
        let input = try Data(contentsOf: url)
        print("input", SHA256.hash(data: input).compactMap { String(format:"%02x", $0) }.joined())
        let clock = { ProcessInfo.processInfo.systemUptime * 1000 }
        let cache = SystemBackdrop()
        guard await cache.image(load: { nil }) == nil else { exit(6) }
        for mode in ["full","thumb","backdrop","cache-cold","cache-repeat","cache-repeat","backdrop","thumb","full"] {
            let start = clock()
            let image: CGImage?
            if mode.hasPrefix("cache") {
                image = await cache.image { loadLockscreenBackdrop([url.path]) }
            } else if mode == "backdrop" {
                image = loadLockscreenBackdrop([url.path])
            } else {
                image = autoreleasepool {
                    guard let src = CGImageSourceCreateWithData(input as CFData, nil) else { return nil }
                    let idx = CGImageSourceGetPrimaryImageIndex(src)
                    if mode == "full" { return CGImageSourceCreateImageAtIndex(src, idx, nil) }
                    let opts: [CFString:Any] = [kCGImageSourceShouldCacheImmediately:true,
                        kCGImageSourceCreateThumbnailFromImageAlways:true, kCGImageSourceCreateThumbnailWithTransform:true,
                        kCGImageSourceThumbnailMaxPixelSize:512]
                    return CGImageSourceCreateThumbnailAtIndex(src,idx,opts as CFDictionary)
                }
            }
            guard let cg = image else { exit(3) }
            let decoded = clock()
            try autoreleasepool {
                let w = cg.width, h = cg.height
                guard w > 0, h > 0, w <= 8192, h <= 8192, let space = CGColorSpace(name: CGColorSpace.sRGB),
                      let ctx = CGContext(data:nil,width:w,height:h,bitsPerComponent:8,bytesPerRow:w*4,
                        space:space,bitmapInfo:CGImageAlphaInfo.premultipliedLast.rawValue | CGBitmapInfo.byteOrder32Big.rawValue)
                else { exit(4) }
                ctx.setBlendMode(.copy)
                ctx.draw(cg,in:CGRect(x:0,y:0,width:w,height:h))
                let end = clock()
                guard let ptr=ctx.data else { exit(5) }
                let sum = SHA256.hash(data:Data(bytesNoCopy:ptr,count:w*h*4,deallocator:.none))
                let values:[String:Any] = ["mode":mode,"width":w,"height":h,"create_ms":decoded-start,
                    "draw_ms":end-decoded,"total_ms":end-start,"rgba":sum.map {String(format:"%02x",$0)}.joined()]
                print(String(data:try JSONSerialization.data(withJSONObject:values,options:.sortedKeys),encoding:.utf8)!)
                withExtendedLifetime(ctx) {}
            }
        }
    }
}
