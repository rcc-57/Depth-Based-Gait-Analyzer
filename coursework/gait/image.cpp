#include "image.hpp"

#include <CoreGraphics/CoreGraphics.h>
#include <ImageIO/ImageIO.h>

#include <memory>
#include <stdexcept>

namespace gait
{
void save_jpeg(const fs::path &path, const rs2::video_frame &rgb, const std::vector<Mark> &marks)
{
    const int width = rgb.get_width(), height = rgb.get_height();
    const auto stride = rgb.get_stride_in_bytes();
    const auto *pixels = static_cast<const UInt8 *>(rgb.get_data());
    std::unique_ptr<std::remove_pointer_t<CGDataProviderRef>, decltype(&CGDataProviderRelease)>
        provider(CGDataProviderCreateWithData(nullptr, pixels, stride * height, nullptr), CGDataProviderRelease);
    std::unique_ptr<std::remove_pointer_t<CGColorSpaceRef>, decltype(&CGColorSpaceRelease)>
        space(CGColorSpaceCreateDeviceRGB(), CGColorSpaceRelease);
    std::unique_ptr<std::remove_pointer_t<CGImageRef>, decltype(&CGImageRelease)>
        source(CGImageCreate(width, height, 8, 24, stride, space.get(), kCGImageAlphaNone,
                             provider.get(), nullptr, false, kCGRenderingIntentDefault), CGImageRelease);
    const int out_width = std::min(width, 800);
    const int out_height = out_width * height / width;
    std::unique_ptr<std::remove_pointer_t<CGContextRef>, decltype(&CGContextRelease)>
        canvas(CGBitmapContextCreate(nullptr, out_width, out_height, 8, out_width * 4,
                                     space.get(), kCGImageAlphaNoneSkipLast), CGContextRelease);
    if (!source || !canvas)
        throw std::runtime_error("Cannot create RGB preview");
    CGContextDrawImage(canvas.get(), CGRectMake(0, 0, out_width, out_height), source.get());
    for (const auto &mark : marks)
    {
        const double x = mark.x * out_width / width, y = out_height - mark.y * out_height / height;
        CGContextSetRGBFillColor(canvas.get(), mark.left ? 0.3 : 1., mark.metric ? 0.9 : 0.48,
                                 mark.left ? 0.95 : 0.22, 1.);
        CGContextFillEllipseInRect(canvas.get(), CGRectMake(x - 3, y - 3, 6, 6));
        if (mark.contact)
        {
            CGContextSetRGBStrokeColor(canvas.get(), 1, 1, 1, 1);
            CGContextSetLineWidth(canvas.get(), 2.);
            CGContextStrokeEllipseInRect(canvas.get(), CGRectMake(x - 9, y - 9, 18, 18));
        }
    }
    std::unique_ptr<std::remove_pointer_t<CGImageRef>, decltype(&CGImageRelease)>
        image(CGBitmapContextCreateImage(canvas.get()), CGImageRelease);
    auto url = CFURLCreateFromFileSystemRepresentation(nullptr,
        reinterpret_cast<const UInt8 *>(path.c_str()), path.string().size(), false);
    std::unique_ptr<std::remove_pointer_t<CGImageDestinationRef>, decltype(&CFRelease)>
        dest(CGImageDestinationCreateWithURL(url, CFSTR("public.jpeg"), 1, nullptr), CFRelease);
    CFRelease(url);
    if (!dest || !image)
        throw std::runtime_error("Cannot open preview: " + path.string());
    CGImageDestinationAddImage(dest.get(), image.get(), nullptr);
    if (!CGImageDestinationFinalize(dest.get()))
        throw std::runtime_error("Cannot write preview: " + path.string());
}
}
