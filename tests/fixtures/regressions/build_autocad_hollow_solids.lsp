;; SPDX-License-Identifier: CC0-1.0
;; Recipe for tests/fixtures/regressions/autocad_hollow_solids.dxf.
;; Run in a new drawing from acad.dwt (AutoCAD 2027): (load "build_autocad_hollow_solids.lsp") (fx:build)
;; then DXFOUT, version 2018, 16 decimal places.
;; Each solid gets its own layer so tests can find it by layer name.
;; Every solid has hollow spaces that do not reach its outside: ACIS stores each as a further shell of the lump.
(defun lay (n) (command "_.-LAYER" "_M" n ""))
(defun box (a b) (command "_.BOX" a b) (entlast))
(defun cnt (/ ss) (setq ss (ssget "_X" '((0 . "3DSOLID")))) (if ss (sslength ss) 0))
(defun rep (tag) (princ (strcat "\nSTEP " tag " solids=" (itoa (cnt)))) (princ))
(defun fx:build (/ a b c)
  (setvar "OSMODE" 0) (setvar "DELOBJ" 1) (setvar "CMDECHO" 1) (setvar "EXPERT" 5)
  (command "_.UCS" "_W")
  ;; 1. box with a spherical hollow space (a shell made of one face without edges)
  (lay "VOID_SPHERE") (setq a (box '(0 0 0) '(20 20 20))) (command "_.SPHERE" '(8 9 11) 5) (setq b (entlast))
  (command "_.SUBTRACT" a "" b "") (rep "VOID_SPHERE")
  ;; 2. box with a box-shaped hollow space
  (lay "VOID_BOX") (setq a (box '(40 0 0) '(60 20 20))) (setq b (box '(44 5 6) '(52 12 16)))
  (command "_.SUBTRACT" a "" b "") (rep "VOID_BOX")
  ;; 3. box with two separate hollow spaces (three shells in one lump)
  (lay "TWO_VOIDS") (setq a (box '(80 0 0) '(100 20 20))) (setq b (box '(82 2 2) '(88 8 8)))
  (setq c (box '(91 10 9) '(98 18 18))) (command "_.SUBTRACT" a "" b c "") (rep "TWO_VOIDS")
  ;; 4. hollow box with a loose block inside the hollow space (two lumps, the first with two shells)
  (lay "VOID_WITH_ISLAND") (setq a (box '(120 0 0) '(140 20 20))) (setq b (box '(123 3 3) '(137 17 17)))
  (command "_.SUBTRACT" a "" b "") (setq b (box '(128 8 8) '(132 12 13))) (command "_.UNION" a b "") (rep "VOID_WITH_ISLAND")
  ;; 5. two box-shaped hollow spaces that share one edge (one non-manifold inner shell)
  (lay "VOIDS_EDGE_TOUCH") (setq a (box '(120 40 0) '(140 60 20))) (setq b (box '(123 43 3) '(130 50 10)))
  (setq c (box '(130 50 3) '(137 57 10))) (command "_.SUBTRACT" a "" b c "") (rep "VOIDS_EDGE_TOUCH")
  ;; 6. box with a torus-shaped hollow space
  (lay "VOID_TORUS") (setq a (box '(0 100 0) '(30 130 20))) (command "_.TORUS" '(15 115 10) 8 3) (setq b (entlast))
  (command "_.SUBTRACT" a "" b "") (rep "VOID_TORUS")
  ;; 7. box with a cylinder-shaped and a cone-shaped hollow space
  (lay "VOID_CYL_CONE") (setq a (box '(40 100 0) '(60 120 20))) (command "_.CYLINDER" '(46 106 4) 3 8) (setq b (entlast))
  (command "_.CONE" '(54 114 5) 4 10) (setq c (entlast)) (command "_.SUBTRACT" a "" b c "") (rep "VOID_CYL_CONE")
  ;; 8. hollow ball: both shells are a single sphere face without edges
  (lay "SPHERE_SHELL") (command "_.SPHERE" '(90 110 10) 9) (setq a (entlast)) (command "_.SPHERE" '(90 110 10) 6)
  (setq b (entlast)) (command "_.SUBTRACT" a "" b "") (rep "SPHERE_SHELL")
  (princ "\nBUILD-DONE") (princ))
