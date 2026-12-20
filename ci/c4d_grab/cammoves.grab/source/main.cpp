/* CamMoves3D viewport grab for Cinema 4D.
   Hidden command: Python sets width and output path in the world container and calls
   c4d.CallCommand(ID_GRAB). The main thread only copies the active viewport image
   (BaseDraw::GetViewportImage); a worker thread downsamples it and writes a JPEG
   (path.tmp -> rename), so Python sees a complete file appear and the main thread stays free. */
#include "c4d_plugin.h"
#include "c4d_resource.h"
#include "c4d.h"
#include "c4d_basedraw.h"
#include "c4d_basebitmap.h"
#include "c4d_thread.h"
#include "maxon/gfx_image.h"
#include "maxon/gfx_image_pixelformats.h"
#include "maxon/spinlock.h"
#include <stdio.h>
#include <string.h>

using namespace cinema;

static const Int32 ID_GRAB     = 1076394;   // plugin IDs registered at Maxon (Plugin Cafe)
static const Int32 ID_SETTINGS = 1076395;   // world container: sub-container 1 = width, 2 = JPEG path, 3 = result

static maxon::Result<void> Encode(const maxon::ImageRef& img, Int32 w, const maxon::String& path)
{
	iferr_scope;
	const maxon::Int sw = img.GetWidth();
	const maxon::Int sh = img.GetHeight();
	if (sw <= 0 || sh <= 0)
		return maxon::IllegalStateError(MAXON_SOURCE_LOCATION);
	if (w > sw)
		w = (Int32)sw;
	Int32 h = (Int32)(sh * w / sw);
	if (h < 2)
		h = 2;

	const maxon::PixelFormat fmt = maxon::PixelFormats::RGB::U8();
	const maxon::GetPixelHandlerStruct rd = img.GetPixelHandler(fmt, fmt.GetChannelOffsets(), maxon::ColorProfile(),
		maxon::GETPIXELHANDLERFLAGS::NONE, nullptr) iferr_return;

	maxon::BaseArray<maxon::UChar> row;
	row.Resize(sw * 3) iferr_return;
	maxon::BaseArray<maxon::UChar> outRow;
	outRow.Resize(w * 3) iferr_return;
	maxon::PixelMutableBuffer buf(row.GetFirst(), fmt.GetBitsPerPixel());

	AutoAlloc<BaseBitmap> bmp;
	if (!bmp || bmp->Init(w, h, 24) != IMAGERESULT::OK)
		return maxon::OutOfMemoryError(MAXON_SOURCE_LOCATION);

	for (Int32 y = 0; y < h; ++y)
	{
		const maxon::Int sy = (maxon::Int)y * sh / h;
		rd.GetPixel(maxon::ImagePos(0, sy, sw), buf, maxon::GETPIXELFLAGS::NONE) iferr_return;
		for (Int32 x = 0; x < w; ++x)
		{
			const maxon::Int sx = (maxon::Int)x * sw / w;
			outRow[x * 3 + 0] = row[sx * 3 + 0];
			outRow[x * 3 + 1] = row[sx * 3 + 1];
			outRow[x * 3 + 2] = row[sx * 3 + 2];
		}
		bmp->SetPixelCnt(0, y, w, outRow.GetFirst(), COLORBYTES_RGB, COLORMODE::RGB, PIXELCNT::NONE);
	}

	const maxon::String tmp = path + ".tmp"_s;
	BaseContainer opts;
	opts.SetInt32(JPGSAVER_QUALITY, 80);
	if (bmp->Save(Filename(tmp), FILTER_JPG, &opts, SAVEBIT::NONE) != IMAGERESULT::OK)
		return maxon::UnexpectedError(MAXON_SOURCE_LOCATION);

#if defined(MAXON_TARGET_WINDOWS)
	// Windows rename() does not replace an existing file; Unicode-safe C4D calls instead.
	// Between the two calls the JPEG is briefly missing; Python treats that as "no new frame".
	GeFKill(Filename(path));
	if (!GeFRename(Filename(tmp), Filename(path)))
		return maxon::UnexpectedError(MAXON_SOURCE_LOCATION);
#else
	const maxon::BaseArray<maxon::Char> a = tmp.GetCString() iferr_return;
	const maxon::BaseArray<maxon::Char> b = path.GetCString() iferr_return;
	rename(a.GetFirst(), b.GetFirst());   // atomic: Python never reads a half-written file
#endif
	return maxon::OK;
}

class EncodeThread : public C4DThread
{
public:
	maxon::Spinlock lock;
	maxon::ImageRef pending;
	Int32 width = 480;
	maxon::String path;
	Bool has = false;

	void Submit(const maxon::ImageRef& img, Int32 w, const maxon::String& p)
	{
		maxon::ScopedLock l(lock);
		pending = img;    // newer frame replaces an unencoded older one
		width = w;
		path = p;
		has = true;
	}

	virtual void Main()
	{
		while (!TestBreak())
		{
			maxon::ImageRef img;
			Int32 w = 0;
			maxon::String p;
			{
				maxon::ScopedLock l(lock);
				if (has)
				{
					img = pending;
					w = width;
					p = path;
					pending = maxon::ImageRef();
					has = false;
				}
			}
			if (img == nullptr)
			{
				GeSleep(1);
				continue;
			}
			iferr (Encode(img, w, p))
			{
			}
		}
	}

	virtual const Char* GetThreadName()
	{
		return "CamMoves3D encode";
	}
};

static EncodeThread* g_encoder = nullptr;

class CamMovesGrab : public CommandData
{
public:
	virtual Bool Execute(BaseDocument* doc, GeDialog* parentManager)
	{
		BaseContainer* wc = GetWorldContainerInstance();
		if (!wc)
			return true;
		BaseContainer bc = wc->GetContainer(ID_SETTINGS);
		if (!doc)
			return true;
		BaseDraw* bd = doc->GetActiveBaseDraw();
		if (!bd)
			return true;

		if (!g_encoder)
		{
			g_encoder = NewObjClear(EncodeThread);
			if (!g_encoder)
				return true;
			g_encoder->Start();
		}

		maxon::ImageRef img;
		bd->GetViewportImage(img);
		if (img == nullptr)
			return true;
		Int32 w = bc.GetInt32(1, 480);
		if (w < 64)
			w = 64;
		g_encoder->Submit(img, w, bc.GetString(2));
		bc.SetInt32(3, 1);
		wc->SetContainer(ID_SETTINGS, bc);
		return true;
	}
};

cinema::Bool cinema::PluginStart()
{
	return RegisterCommandPlugin(ID_GRAB, "CamMoves3D viewport grab"_s, PLUGINFLAG_HIDE, nullptr,
		"Internal: viewport image for CamMoves3D"_s, NewObjClear(CamMovesGrab));
}

void cinema::PluginEnd()
{
	if (g_encoder)
	{
		g_encoder->End(true);
		DeleteObj(g_encoder);
	}
}

cinema::Bool cinema::PluginMessage(cinema::Int32 id, void* data)
{
	switch (id)
	{
		case C4DPL_INIT_SYS:
			return g_resource.Init();
	}
	return false;
}
