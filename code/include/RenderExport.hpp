#pragma once
#ifndef __RT_RENDER_EXPORT_HPP__
#define __RT_RENDER_EXPORT_HPP__

// 渲染结果导出（大作业 A1 · M1）
//
// 框架的 UI 只能把渲染结果显示在面板里，而窗口固定 1600x900，
// 截图拿不到渲染的原始分辨率（报告需要 >=1080p 的图）。
//
// 这里提供一个"零依赖、不改变默认行为"的导出通道：
//   - 设了环境变量 NR_RENDER_OUT 才会写盘，没设就什么都不做；
//   - 按扩展名决定格式：.png -> PNG，其它 -> 24 位 BMP；
//   - 路径以 \ 或 / 结尾时，自动生成 render_<时间戳>_<宽>x<高>.bmp；
//   - 不引入任何图像库：zlib 流用 deflate 的"存储块"(BTYPE=00) 自己拼，
//     文件比压缩后大一些（1920x1080 约 6 MB），但完全合法、任何软件都能打开。
//
// 行序：渲染缓冲里 index 0 是画面最上面一行（与 PNG 的扫描顺序一致）。
// PNG 自上而下，BMP 与 PFM 的标准都是自下而上，所以 PNG 顺序写、BMP/PFM 倒序写。

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#include "geometry/vec.hpp"
#include "server/Server.hpp"

// 大作业 A1 · M1/M4：把渲染结果写盘（PNG/BMP）。
// M4 从 components/ray_tracing/include/ 移到 code/include/，这样框架自带的
// SimplePathTracer 组件也能复用同一套导出代码（M4 的同门对比图要用）。
namespace Export
{
    using namespace NRenderer;
    using namespace std;

        // ---------------------------------------------------------------- 基础工具
        inline unsigned char toByte(float v) {
            if (!(v > 0.f)) return 0;          // NaN 也走这里
            if (v > 1.f) v = 1.f;
            return (unsigned char)(v * 255.f + 0.5f);
        }

        inline void putU32le(unsigned char* p, unsigned int v) {
            p[0] = (unsigned char)(v & 0xFF);
            p[1] = (unsigned char)((v >> 8) & 0xFF);
            p[2] = (unsigned char)((v >> 16) & 0xFF);
            p[3] = (unsigned char)((v >> 24) & 0xFF);
        }

        inline void putU32be(unsigned char* p, unsigned int v) {
            p[0] = (unsigned char)((v >> 24) & 0xFF);
            p[1] = (unsigned char)((v >> 16) & 0xFF);
            p[2] = (unsigned char)((v >> 8) & 0xFF);
            p[3] = (unsigned char)(v & 0xFF);
        }

        // ---------------------------------------------------------------- CRC32
        inline unsigned int crcTable[256];
        inline bool crcTableReady = false;

        inline void initCrcTable() {
            if (crcTableReady) return;
            for (unsigned int n = 0; n < 256; n++) {
                unsigned int c = n;
                for (int k = 0; k < 8; k++)
                    c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
                crcTable[n] = c;
            }
            crcTableReady = true;
        }

        inline unsigned int crc32Of(const unsigned char* data, size_t len) {
            initCrcTable();
            unsigned int c = 0xFFFFFFFFu;
            for (size_t i = 0; i < len; i++)
                c = crcTable[(c ^ data[i]) & 0xFFu] ^ (c >> 8);
            return c ^ 0xFFFFFFFFu;
        }

        // ---------------------------------------------------------------- Adler32
        inline unsigned int adler32Of(const unsigned char* data, size_t len) {
            unsigned int a = 1, b = 0;
            size_t i = 0;
            while (i < len) {
                // 5552 是保证不溢出的最大分块长度
                const size_t block = (len - i < 5552) ? (len - i) : 5552;
                for (size_t k = 0; k < block; k++) {
                    a += data[i + k];
                    b += a;
                }
                a %= 65521u;
                b %= 65521u;
                i += block;
            }
            return (b << 16) | a;
        }

        // ---------------------------------------------------------------- BMP
        inline bool writeBmp(const RGBA* pixels, unsigned int width, unsigned int height, const string& path) {
            if (!pixels || width == 0 || height == 0) return false;

            FILE* fp = fopen(path.c_str(), "wb");
            if (!fp) return false;

            const unsigned int rowSize = (width * 3u + 3u) & ~3u;      // 每行 4 字节对齐
            const unsigned int dataSize = rowSize * height;
            const unsigned int fileSize = 54u + dataSize;

            unsigned char header[54] = {0};
            header[0] = 'B';
            header[1] = 'M';
            putU32le(header + 2, fileSize);
            putU32le(header + 10, 54u);
            putU32le(header + 14, 40u);
            putU32le(header + 18, width);
            putU32le(header + 22, height);      // 正数 = 自下而上
            header[26] = 1;
            header[28] = 24;
            putU32le(header + 34, dataSize);
            putU32le(header + 38, 2835u);       // 72 DPI
            putU32le(header + 42, 2835u);

            bool ok = fwrite(header, 1, sizeof(header), fp) == sizeof(header);

            vector<unsigned char> row(rowSize);
            for (unsigned int y = 0; ok && y < height; y++) {
                // BMP 第 0 行 = 图像最下面一行；渲染缓冲 index 0 = 图像最上面一行
                // （RayTracer 写像素时是 pixels[(height - i - 1) * width + j]）
                const RGBA* src = pixels + (size_t)(height - 1 - y) * width;
                for (unsigned int x = 0; x < width; x++) {
                    row[x * 3 + 0] = toByte(src[x].b);      // BMP 是 BGR
                    row[x * 3 + 1] = toByte(src[x].g);
                    row[x * 3 + 2] = toByte(src[x].r);
                }
                for (unsigned int x = width * 3u; x < rowSize; x++) row[x] = 0;
                ok = fwrite(row.data(), 1, rowSize, fp) == rowSize;
            }
            fclose(fp);
            return ok;
        }

        // ---------------------------------------------------------------- PNG
        // 写一个 PNG 块（长度 + 类型 + 数据 + CRC）
        inline bool writePngChunk(FILE* fp, const char type[4], const vector<unsigned char>& data) {
            unsigned char head[8];
            putU32be(head, (unsigned int)data.size());
            memcpy(head + 4, type, 4);
            if (fwrite(head, 1, 8, fp) != 8) return false;
            if (!data.empty() && fwrite(data.data(), 1, data.size(), fp) != data.size()) return false;

            vector<unsigned char> crcBuf(4 + data.size());
            memcpy(crcBuf.data(), type, 4);
            if (!data.empty()) memcpy(crcBuf.data() + 4, data.data(), data.size());

            unsigned char crc[4];
            putU32be(crc, crc32Of(crcBuf.data(), crcBuf.size()));
            return fwrite(crc, 1, 4, fp) == 4;
        }

        // 把原始扫描线数据包成 zlib 流（deflate 存储块，不做熵编码）
        inline void wrapZlibStored(const vector<unsigned char>& raw, vector<unsigned char>& out) {
            out.reserve(raw.size() + raw.size() / 65535 * 5 + 16);
            out.push_back(0x78);    // CMF: deflate, 32K 窗口
            out.push_back(0x01);    // FLG: 无预置字典，校验位合法

            size_t pos = 0;
            while (pos < raw.size()) {
                const size_t len = (raw.size() - pos < 65535) ? (raw.size() - pos) : 65535;
                const bool final = (pos + len == raw.size());
                out.push_back(final ? 0x01 : 0x00);                 // BFINAL + BTYPE=00
                out.push_back((unsigned char)(len & 0xFF));
                out.push_back((unsigned char)((len >> 8) & 0xFF));
                const unsigned int nlen = ~(unsigned int)len;
                out.push_back((unsigned char)(nlen & 0xFF));
                out.push_back((unsigned char)((nlen >> 8) & 0xFF));
                out.insert(out.end(), raw.begin() + pos, raw.begin() + pos + len);
                pos += len;
            }

            unsigned char tail[4];
            putU32be(tail, adler32Of(raw.data(), raw.size()));
            out.insert(out.end(), tail, tail + 4);
        }

        inline bool writePng(const RGBA* pixels, unsigned int width, unsigned int height, const string& path) {
            if (!pixels || width == 0 || height == 0) return false;

            // 1) 原始扫描线：每行 1 字节滤波类型(0) + RGB
            const size_t stride = (size_t)width * 3 + 1;
            vector<unsigned char> raw(stride * height);
            for (unsigned int y = 0; y < height; y++) {
                // PNG 第 0 行 = 图像最上面一行，与渲染缓冲的 index 0 一致 -> 顺序写即可
                const RGBA* src = pixels + (size_t)y * width;
                unsigned char* dst = raw.data() + (size_t)y * stride;
                dst[0] = 0;
                for (unsigned int x = 0; x < width; x++) {
                    dst[1 + x * 3 + 0] = toByte(src[x].r);
                    dst[1 + x * 3 + 1] = toByte(src[x].g);
                    dst[1 + x * 3 + 2] = toByte(src[x].b);
                }
            }

            // 2) zlib 流
            vector<unsigned char> idat;
            wrapZlibStored(raw, idat);

            // 3) IHDR
            vector<unsigned char> ihdr(13);
            putU32be(ihdr.data() + 0, width);
            putU32be(ihdr.data() + 4, height);
            ihdr[8] = 8;      // 位深
            ihdr[9] = 2;      // 颜色类型 2 = RGB
            ihdr[10] = 0;     // 压缩方法
            ihdr[11] = 0;     // 滤波方法
            ihdr[12] = 0;     // 非隔行

            FILE* fp = fopen(path.c_str(), "wb");
            if (!fp) return false;

            static const unsigned char signature[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
            bool ok = fwrite(signature, 1, 8, fp) == 8;
            ok = ok && writePngChunk(fp, "IHDR", ihdr);
            ok = ok && writePngChunk(fp, "IDAT", idat);
            vector<unsigned char> empty;
            ok = ok && writePngChunk(fp, "IEND", empty);
            fclose(fp);
            return ok;
        }

        // ---------------------------------------------------------------- 统一入口
        inline bool hasPngExtension(const string& path) {
            if (path.size() < 4) return false;
            string ext = path.substr(path.size() - 4);
            for (size_t i = 0; i < ext.size(); i++)
                ext[i] = (char)tolower((unsigned char)ext[i]);
            return ext == ".png";
        }

        inline bool writeImage(const RGBA* pixels, unsigned int width, unsigned int height, const string& path) {
            return hasPngExtension(path)
                 ? writePng(pixels, width, height, path)
                 : writeBmp(pixels, width, height, path);
        }

        // 若设置了 NR_RENDER_OUT 就导出，否则什么都不做
        //
        // NR_RENDER_OUT 支持两种写法：
        //   1) 完整文件路径    D:\pics\M1_01.png   -> 就写这个文件（扩展名决定格式）
        //   2) 以 \ 或 / 结尾  D:\pics\evidence\   -> 自动命名 render_<时间戳>_<宽>x<高>.bmp
        //      想直接得到 PNG，就用写法 1（每个里程碑把文件名写死，最省事）
        inline string resolvePath(unsigned int width, unsigned int height) {
            const char* raw = getenv("NR_RENDER_OUT");
            if (!raw || !*raw) return string();

            string path(raw);
            const char last = path.back();
            if (last != '\\' && last != '/') return path;

            time_t now = time(nullptr);
            tm t{};
#ifdef _WIN32
            localtime_s(&t, &now);
#else
            localtime_r(&now, &t);
#endif
            char stamp[32] = {0};
            strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &t);

            path += "render_" + string(stamp) + "_"
                  + to_string(width) + "x" + to_string(height) + ".bmp";
            return path;
        }

        // ------------------------------------------------------------------ 大作业 A1 · M6
        // PFM（Portable Float Map）：**线性浮点** HDR 图像格式，适合存"色调映射之前"的渲染结果。
        //   文件头：  PF\n<width> <height>\n-1.0\n
        //   像素体：  每像素 3 个 float32（R,G,B），**行序自下而上**，-1.0 表示小端。
        // 像素缓冲区行 0 是画面最上面一行（与 PNG 一致），而 PFM 的行序是自下而上，
        // 所以这里要从最后一行往前倒着写。（M6 初次实现误以为行 0 在下面而正序写了，
        // 用 M6_07 和同名 PNG 逐像素比对时发现上下颠倒，已修正。）
        inline bool writePfm(const RGBA* pixels, unsigned int width, unsigned int height, const string& path) {
            FILE* fp = fopen(path.c_str(), "wb");
            if (!fp) return false;
            if (fprintf(fp, "PF\n%u %u\n-1.0\n", width, height) < 0) { fclose(fp); return false; }
            vector<float> row((size_t)width * 3);
            bool ok = true;
            for (unsigned int yy = 0; yy < height && ok; yy++) {
                const unsigned int y = height - 1 - yy;    // PFM：先写画面最下面一行
                for (unsigned int x = 0; x < width; x++) {
                    const RGBA& p = pixels[(size_t)y * width + x];
                    row[x * 3 + 0] = p.r;
                    row[x * 3 + 1] = p.g;
                    row[x * 3 + 2] = p.b;
                }
                ok = fwrite(row.data(), sizeof(float), row.size(), fp) == row.size();
            }
            fclose(fp);
            return ok;
        }

        // 把路径的扩展名换成 ext；没有扩展名就追加
        inline string withExtension(const string& path, const string& ext) {
            const size_t dot = path.find_last_of('.');
            const size_t slash = path.find_last_of("\\/");
            if (dot == string::npos || (slash != string::npos && dot < slash)) return path + ext;
            return path.substr(0, dot) + ext;
        }

        // 与 writeNamed 同一套目录规则，只是把扩展名换成 .pfm，写出**线性 HDR**
        inline void writeNamedPfm(const RGBA* pixels, unsigned int width, unsigned int height,
                                  const string& dirName, const string& fileName) {
            if (!pixels || fileName.empty()) return;

            const bool absolute = (fileName.size() > 1 && fileName[1] == ':')
                               || (!fileName.empty() && (fileName[0] == '\\' || fileName[0] == '/'));
            string path;
            const char* dir = (dirName.empty() ? getenv("NR_RENDER_OUT") : dirName.c_str());
            if (absolute) {
                path = fileName;
            }
            else if (dir && *dir) {
                path = dir;
                if (path.back() != '\\' && path.back() != '/') path += '\\';
                path += fileName;
            }
            else {
                path = fileName;
            }
            path = withExtension(path, ".pfm");

            auto& logger = getServer().logger;
            if (writePfm(pixels, width, height, path)) {
                logger.success(string("[RenderExport] 已导出 HDR(线性浮点) ") + path
                             + "  (" + to_string(width) + "x" + to_string(height) + ", PFM 32F)");
            }
            else {
                logger.warning(string("[RenderExport] HDR 导出失败: ") + path);
            }
        }

        // 用 UI 里填的文件名 + 环境变量 NR_RENDER_OUT（当作目录）写盘
        // 这样同一个会话里连续渲染多张图，只要改 UI 里的名字，不需要重启程序
        inline void writeNamed(const RGBA* pixels, unsigned int width, unsigned int height,
                                const string& dirName, const string& fileName) {
            if (fileName.empty()) return;

            const bool absolute = (fileName.size() > 1 && fileName[1] == ':')
                               || (!fileName.empty() && (fileName[0] == '\\' || fileName[0] == '/'));

            string path;
            // 目录优先级：UI 里填的 > 环境变量 NR_RENDER_OUT > 当前工作目录
            const char* dir = (dirName.empty() ? getenv("NR_RENDER_OUT") : dirName.c_str());
            if (absolute) {
                path = fileName;
            }
            else if (dir && *dir) {
                path = dir;
                if (path.back() != '\\' && path.back() != '/') path += '\\';
                path += fileName;
            }
            else {
                path = fileName;      // 没设目录就写到当前工作目录
            }

            // 没写扩展名时默认 PNG
            if (path.find_last_of('.') == string::npos
                || path.find_last_of('.') < path.find_last_of("\\/")) {
                path += ".png";
            }

            auto& logger = getServer().logger;
            if (writeImage(pixels, width, height, path)) {
                logger.success(string("[RenderExport] 已导出 ") + path
                             + "  (" + to_string(width) + "x" + to_string(height)
                             + (hasPngExtension(path) ? ", PNG" : ", 24bit BMP") + ")");
            }
            else {
                logger.warning(string("[RenderExport] 导出失败（目录不存在或不可写？）: ") + path);
            }
        }

        inline void ifRequested(const RGBA* pixels, unsigned int width, unsigned int height) {
            const string path = resolvePath(width, height);
            if (path.empty()) return;

            auto& logger = getServer().logger;
            if (writeImage(pixels, width, height, path)) {
                logger.success(string("[RenderExport] 已导出 ") + path
                             + "  (" + to_string(width) + "x" + to_string(height)
                             + (hasPngExtension(path) ? ", PNG" : ", 24bit BMP") + ")");
            }
            else {
                logger.warning(string("[RenderExport] 导出失败（目录不存在或不可写？）: ") + path);
            }
        }
    }

#endif
