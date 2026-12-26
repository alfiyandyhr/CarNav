CFLAGS ?= -g -O2 -Wall
PKG_CONFIG ?= pkg-config
PACKAGES := glfw3 ftgl freetype2

ifeq ($(shell uname -s),Darwin)
OPENGL_CPPFLAGS := -DGL_SILENCE_DEPRECATION
OPENGL_LIBS := -framework OpenGL
DEPENDENCY_HINT := Install them with: brew install pkgconf glfw ftgl
else
OPENGL_LIBS := -lGL -lm
endif

carnav: main-new.c makefile
	@$(PKG_CONFIG) --exists --print-errors $(PACKAGES) || { \
	    echo 'CarNav requires pkg-config, GLFW 3, FTGL, and FreeType. $(DEPENDENCY_HINT)' >&2; \
	    exit 1; \
	}
	$(CC) $(CPPFLAGS) $(OPENGL_CPPFLAGS) $(CFLAGS) \
	    $$($(PKG_CONFIG) --cflags $(PACKAGES)) $< $(LDFLAGS) \
	    $$($(PKG_CONFIG) --libs $(PACKAGES)) $(OPENGL_LIBS) $(LDLIBS) -o $@

.PHONY: clean
clean:
	$(RM) carnav
