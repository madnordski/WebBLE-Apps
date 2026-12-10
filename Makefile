# Makefile -- Can-Go WebBLE publication
# $Revision: 1.2 $
# $Date: 2026/12/10 15:56:58 $

# Local Git checkout; adjust to match your installation.
REPO = WebBLE-Apps

# Files to publish, relative to this development directory.
FILES = CanGo.html index.html Makefile
MESSAGE = Update Can-Go WebBLE application

.DEFAULT_GOAL := publish
.PHONY: publish status diff help

publish:
	git -C "$(REPO)" rev-parse --is-inside-work-tree
	cp -- $(FILES) "$(REPO)/"
	git -C "$(REPO)" add -- $(FILES)
	@if git -C "$(REPO)" diff --cached --quiet -- $(FILES); then \
	    echo "No Can-Go changes to commit."; \
	else \
	    git -C "$(REPO)" commit -m "$(MESSAGE)" -- $(FILES); \
	fi
	git -C "$(REPO)" push

status:
	git -C "$(REPO)" status

diff:
	@result=0; for file in $(FILES); do \
	    if [ -f "$(REPO)/$$file" ]; then \
	        diff -u -- "$(REPO)/$$file" "$$file" || { \
	            code=$$?; if [ $$code -gt 1 ]; then result=$$code; fi; \
	        }; \
	    else \
	        echo "$$file: New file in repository"; \
	    fi; \
	done; exit $$result

help:
	@echo "make [publish]  Copy, commit and push Can-Go web files"
	@echo "make status     Show Git repository status"
	@echo "make diff       Compare development and repository files"
	@echo "make help       Show this help"
	@echo 'Override commit message: make MESSAGE="Description of change"'
