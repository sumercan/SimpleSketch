# CODEMAP — dosya haritası (OTOMATİK ÜRETİLİR: `bash tools/gen_codemap.sh > CODEMAP.md`)

Her satır: `modül (satır sayısı)` — görev; sonra `ad:satır` biçiminde üst düzey tanımlar (.cpp/.kt'den fonksiyonlar, .h'den sınıflar). Satır numarası için `grep -n` ile doğrula. Görevler `tools/codemap_roles.txt`'te.


## cpp
- **ShapeBox** (792) — Veri sahibi (shapes, points, bodies, kısıt listeleri, geri-al durumu) + ince cephe; mantık modüllere delege · [ShapeBox:26] create_point:38 create_line:42 create_arc:46 create_ring:51 create_rect:55 create_polygon:59 create_ellipse:63 reloadGPU:67 findShapeAt:71 findShapeNearestBody:75 deleteSelected:79 toggleConstructionSelected:83 setShowConstruction:87 selectInBox:95 translateSelectedBy:99 clearAllSelections:103 clearSelectionsExcept:107 isDerivedIntersectionPoint:111 promoteDerivedPoint:115 hasAnyConstraintReferencing:119 getSelectedShapeInfo:123 clear:127 save:133 load:137 pushState:151 undo:158 redo:163 consumeConstraintWarning:168 trimAt:178 extendAt:188 restoreSceneFrom:196 releaseConstraintsForEndpointMove:206 runCornerToolGuarded:217 runCornerToolGuardedFn:237 filletAt:242 chamferAt:249 offsetAt:256 mirrorAt:260 mirrorProfileAt:264 arrayAt:268 …(+50)
- **native-lib** (760) — JNI köprüsü (Kotlin ↔ C++): çizim, kısıt, diyalog, dosya · getShapeBox:41

## constraints
- **ConstraintList** (272) — Kısıtlama listesi paneli verisi · [ConstraintList:29] shapeName:11 gripName:28 shapeGrip:41 gripLabel:48 axisName:52 num:61 typeInfo:72 labelFor:93 labelForGroup:139 sanitize:156 describe:161 setHidden:180 …(+3)
- **ConstraintTypes** (156) — GeometricConstraintType / CoincidentMasterCategory enum'ları, GeometricConstraint, CoincidentGroup · [IntersectionRecord:8 CoincidentMasterCategory:14 GeometricConstraintType:17 GeometricConstraint:43 CoincidentGroup:141] 

## constraints/solver
- **ConstraintResiduals** (885) — ★ Kısıt DENKLEMLERİ (evalResiduals, readGripXY) — yeni kısıt tipi denklemi buraya · axisReference:21 groupLinksEnd:39 pointOnShapeLinksEnd:58 linePivotIsStart:67 isTJoint:81 evalResiduals:86
- **ConstraintSolver** (3594) — Alt-graf, DOF kanalları, LM iterasyonu, commit/ret, recalculateAll, tam kısıtlılık bayrakları · [ConstraintSystem:15 ConstraintSolver:106] isCircleLike:21 channelCountFor:26 liveChannel:68 frozenLineLen:96 gripChannels:102 readChannel:121 readGripXY:132 collectSubgraph:165 isDragChannelFixed:201 buildUnknownVector:228 snapshotSubgraph:378 restoreSubgraph:387 collectSlotPairs:425 choleskySolve:479 solveLinearSystemN:512 conjugateGradientSolve:548 buildJacobianColoring:618 solveConstraints:684 commitConstraintSystem:966 subgraphSpan:1037 polishNearTangentLineArcJoints:1049 lineArcJointCandidates:1140 measureLineArcJointSide:1167 moveLineArcJointToSide:1193 lineArcJointsOffSide:1234 recordLineArcJointSides:1252 recordJointSides:1267 settleLineArcJointSides:1283 nearTangentGapMsg:1301 snapshotSubgraphPublic:1316 restoreSubgraphPublic:1317 settleNearTangentJoints:1318 solveConsistentOrReject:1358 hardResidualL2:1379 gaussNewtonPolish:1386 solveAndCommitOrReject:1464 subgraphSpan:1652 shapesSpan:1653 warnIfInconsistent:1694 dragFirstPassConverged:1713 …(+28)
- **DragSolver** (1375) — İki katmanlı sürükleme çözücüsü (solveFrame), SS_DRAGSTATS sayaçları · [DragSolver:29] stats:20 resetStats:21 clampChannels:26 sparseJacobian:192 solvePhase:247 runPhase:551 objectiveAt:572 flog:587 flogOn:588 solveFrame:614

## constraints/types
- **AngleConstraint** (652) — Açı kısıtı: ekleme, doğrulama, yön, menteşe (pivot) · [AngleConstraint:9] isAngleLocked:15 rotationNeededForValue:30 pickLeastMotionValue:45 pivotAwayVector:63 axisHingeByPin:75 currentLineAxisAngleDeg:86 currentLineLineAngleDeg:103 linesFormNoCorner:115 displayLineLineAngleDeg:135 angleText:140 editPolarStepAngle:154 addAngleFromUser:242 …(+3)
- **CoincidentConstraint** (755) — Çakışık gruplar, orijin/eksen pini, grip konumu, rootSide · [CoincidentConstraint:10] hasHardPositionPin:16 getFixedPointTarget:27 getGripPosition:36 getAllGripRefs:55 getAllGripPositions:85 hasAxisPinnedGrip:91 isBodyDragBlockedByPin:102 projectBodyDragOntoPinnedAxis:108 gripPinCategory:137 findGroupFor:144 coincidentCluster:154 addCoincident:167 linkCoincident:351 dropRedundantPointOnShape:415 weldTangentCorners:433 addCoincidentToAxis:477 removeConstraintsFor:647 removeCoincidentGroupAt:674
- **DimensionalConstraints** (639) — Uzunluk / Yarıçap / Mesafe / Sabit Nokta ekleme, ölçü düzenleme · [DimensionalConstraints:10] continuationTimeoutMsg:26 addWithContinuationOnce:30 addWithContinuation:70 retryWithChamfersRelaxed:84 stepToValue:164 addLength:205 addRadius:212 addEllipseAxis:219 addDistance:228 isRadiusLocked:242 lineEndIsFree:254 preStretchFreeEnd:263 …(+7)
- **GeometricConstraints** (771) — Yatay / Dikey / Paralel / Eş Uzunluk / Teğet / Simetri vb. ekleme · [GeometricConstraints:8] getCircleData:13 setCircleRadius:26 setCircleCenter:32 hasGeometricConstraint:38 hasGeometricConstraintPair:45 removeGeometricConstraintAt:53 rotateLineAboutMid:68 rotateThenSolveOrReject:85 approachAxisDirection:104 addHorizontal:134 addVertical:162 solveGuardedOrReject:207 solvePairOrReject:225 rotateToParallel:250 addParallel:256 isRadiusShape:279 addEqualLength:284 addEqualRadius:304 addConcentric:320 addSymmetric:342 subgraphSpanOf:490 maxChannelShift:526 tangentPeerPairs:590 peerDistances:599 collapsedPeerPairs:612 addTangent:626
- **PointOnShapeConstraint** (221) — Nokta Şekil Üzerinde kısıtı · [PointOnShapeConstraint:8] addPointOnShape:11

## core
- **GLES_Renderer** (2136) — Kamera/GL döngüsü, handleTouch yönlendirmesi, mod yönetimi, ölçü/sabit-nokta/döndür-ölçekle diyalog köprüsü · [DrawMode:23 GLESRenderer:57] onSurfaceCreated:51 setupAxes:78 drawAxes:82 drawBoxSelectPreview:90 onSurfaceChanged:133 zoomToFit:158 resetView:205 getRulerView:212 updateViewMatrix:224 screenToWorld:230 handleTouch:239 isTouchOnEmptyCanvas:454 cancelActiveGesture:458 isIdleForRecording:465 deselectAll:501 handleZoom:509 setMode:519 onSceneReplaced:576 setDrawShape:638 setPolygonSides:643 consumeConstraintWarning:648 hasPendingDimensionRequest:655 getPendingDimensionDefaultValue:660 getPendingDimensionTitle:665 isPendingScaleRequest:695 isPendingRotateRequest:700 applyRotateValue:707 applyScaleValue:716 updateDialogHighlight:727 applyDimensionValue:757 cancelDimensionRequest:765 hasPendingFixedPointRequest:788 getPendingFixedPointDefaultX:793 getPendingFixedPointDefaultY:798 getPendingFixedPointLabel:803 applyFixedPointValue:809 cancelFixedPointRequest:818 hitTestDimensionAt:825 beginDimensionDrag:872 updateDimensionDrag:878 …(+7)
- **ModeDispatcher** (1611) — Dokunma modu işleyicileri (kısıt, ölçü, düzenleme araçları) + processPendingUpdates · [ModeDispatcher:11] findNearestGripSkippingBodies:33 overlapInfo:76 cycleOverlappingPick:82 announceOverlap:97 preferOverlapping:105 findNearestBodyHit:117 handleBoxSelectMode:153 handleIntersectionMode:181 translateConstructionPolygonWith:230 processPendingUpdates:248 handleCoincidentMode:410 handleGeometricConstraintMode:583 handlePairConstraintMode:598 handleFixedPointMode:645 handleDimensionShapeMode:669 handleDimensionPairMode:707 handleLengthMode:788 handleAngleMode:883 resolveTrimTarget:958 handleTrimMode:964 resolveExtendTarget:993 handleExtendMode:1001 handleFilletMode:1031 handleChamferMode:1079 handleOffsetMode:1120 handleSymmetricMode:1149 handleMirrorMode:1234 handleArrayMode:1298 isBodyPart:1339 handleRotateMode:1347 handleScaleMode:1404 handlePointOnShapeMode:1466 handleDeleteConstraintMode:1502
- **SceneLock** (28) — Sahne kilidi (render / dokunma iş parçacığı eşgüdümü)

## drawing
- **DrawingManager** (381) — Aktif çizim aracını tutan orkestratör · [TouchEvent:21 DrawingManager:26] setDrawShape:16 setPolygonSides:52 handleDrawTouch:56 commitSnap:120 previewWillBeGrip:148 idleForRecording:153 cancelDraw:161 onSceneReplaced:169 drawSnapIndicator:178 drawPreview:263

## drawing/tools
- **ArcDrawTool** (235) — Yay çizimi · [ArcDrawTool:10] trackSweep:7 onTouch:24 cancel:79 drawPreview:85 resetPreview:174
- **EllipseDrawTool** (137) — Elips çizimi (iki karşılıklı köşe) · [EllipseDrawTool:11] onTouch:13 cancel:50 drawPreview:56 resetPreview:91
- **IDrawTool** (42) — Çizim aracı arayüzü · [IDrawTool:10] 
- **LineDrawTool** (131) — Çizgi çizimi · [LineDrawTool:8] onTouch:11 cancel:51 drawPreview:57 resetPreview:88
- **PointDrawTool** (76) — Nokta · [PointDrawTool:7] onTouch:6 cancel:26 drawPreview:31 resetPreview:41
- **PolygonDrawTool** (213) — Çokgen · [PolygonDrawTool:16] setSides:14 deletePreviewEdges:21 onTouch:26 cancel:64 drawPreview:70 resetPreview:148
- **PolylineDrawTool** (234) — Çoklu çizgi · [PolylineDrawTool:12] onTouch:11 cancel:88 onSceneReplaced:98 drawPreview:107 resetPreview:155
- **RectDrawTool** (147) — Dikdörtgen · [RectDrawTool:8] deletePreview:12 onTouch:19 cancel:60 drawPreview:66 resetPreview:105
- **RingDrawTool** (152) — Daire (merkez + yarıçap) · [RingDrawTool:9] onTouch:12 cancel:45 drawPreview:51 resetPreview:103

## editing
- **ArrayTool** (540) — Dizi (kapalı profil / açık zincir, tek çözüm) · [ArrayTool:10] arrayGrips:13 isProfileShape:25 endPosition:31 partSize:36 createCopy:44 closedProfile:69 hasTangentBetween:97 connectedChain:105 profileParts:139 isArrayMember:204 linkArcEndsToNeighbourArrays:222 snapStepToNeighbourArray:277 …(+3)
- **ChamferTool** (219) — Pah · [ChamferTool:8] chamferAt:14
- **CornerArtifacts** (411) — Sanal köşe + pah/yuvarlat artefaktları · [CornerArtifacts:17] findFilletArc:9 findFilletArcsForLine:19 findChamferLinesForLine:29 findChamferLine:46 chamferDisplay:64 findVirtualCornersForLine:101 gapCornerMovesWeldedEnd:118 preserveVirtualCorner:148
- **ExtendTool** (342) — Uzat · [ExtendTool:9] sceneReach:10 releaseConstraintsForEndpointMove:34 boundaryAsLine:143 boundaryAsCircle:148 lineCircleNearest:154 acceptIfClose:169 refineExtendPointOnLine:174 refineExtendPointOnCircle:190 extendAt:209
- **FilletTool** (609) — Yuvarlat · [FilletTool:8] describe:50 closestOnCarrier:74 generateLoci:94 intersectLoci:106 wrap2Pi:140 keptSideIsUsable:143 cyclicToArc:172 removedGripFor:217 trimToTangentPoint:234 filletGeneric:296 filletAt:438
- **IntersectionManager** (224) — Kesişim noktası kayıtları · [IntersectionManager:9] addIntersection:10 deleteRecordPoints:98 removeIntersectionsOf:128 removeRecordsContaining:141 clearIntersectionPointsOf:163 recalcIntersectionsOf:170
- **MirrorTool** (329) — Aynala · [MirrorTool:10] linkMirrorCopy:23 isJoinable:44 mirroredEnd:50 partSpan:55 mirrorPartnerOf:63 tangentBetween:71 dropLineEndSymmetry:78 closeMirrorJoints:85 closeAxisJoints:118 discardShape:149 buildReflect:164 mirrorAt:196 …(+2)
- **OffsetTool** (509) — Öteleme · [OffsetTool:8] tailGrip:40 headGrip:41 isChainShape:43 neighborAt:46 gripPos:61 travelTangent:69 offsetEnd:96 setLineEnd:112 setArcEnd:117 carrierOf:126 intersectCarriers:138 wrapTwoPi:164 …(+2)
- **RotateTool** (340) — Döndür · [RotateTool:8] polarGrips:17 linkToPivot:35 linkPolar:59 rotatedCopy:112 rotateAt:148
- **ScaleTool** (177) — Ölçekle · [ScaleTool:8] scaleAt:12 scaleProfileInPlace:60
- **TrimTool** (610) — Kırp · [TrimTool:10] trimWrap2Pi:10 trimParamOf:16 collectEndpointGripsAt:36 collectJoinCluster:57 pointLiesOnShape:83 mirroredAbout:110 addSymmetryLike:127 transferSymmetryToOppositeEnds:139 addCutEndSymmetry:170 trimAt:189

## input
- **InputHandler** (374) — Dokunma / jest durumu · [PendingUpdate:12 InputHandler:19] handlePan:14 handleZoom:46 handleMove:76 cancel:255

## primitives
- **Arc** (651) — Yay şekli · [Basic_Arc:11 Arc:60] isAngleInArc:12 initGPU:80 setupGPU:122 clearGPU:127 draw:132 hitTest:145 updateGeometry:181 setupGPU:295 clearGPU:304 draw:314 hitTest:323 updateFromGrip:363 …(+9)
- **Ellipse** (340) — Elips şekli (eksen kilitleri; kısıt desteği yok) · [Basic_Ellipse:14 Ellipse:30] initGPU:25 setupGPU:62 clearGPU:64 draw:68 hitTest:81 updateGeometry:97 setupGPU:154 clearGPU:161 draw:168 hitTest:176 updateFromGrip:208 toJson:235 …(+3)
- **Line** (381) — Çizgi şekli · [Basic_Line:11 Line:27] initGPU:23 clearGPU:63 setupGPU:68 draw:73 updateGeometry:82 hitTest:113 setupGPU:169 clearGPU:175 draw:182 updateGrip:188 hitTest:206 updateFromGrip:240 …(+4)
- **Point** (237) — Nokta şekli · [Basic_Point:13 Point:30] initGPU:21 setupGPU:51 clearGPU:56 draw:61 updatePosition:75 hitTest:91 setupGPU:124 clearGPU:128 draw:133 hitTest:137 updateFromGrip:145 toJson:154 …(+3)
- **Ring** (335) — Daire (halka) şekli (`radius` public, merkez getCenterX/Y) · [Basic_Ring:11 Ring:26] initGPU:26 setupGPU:75 clearGPU:80 draw:85 hitTest:96 updateGeometry:114 setupGPU:177 clearGPU:182 draw:188 hitTest:193 updateFromGrip:217 setRadiusKeepingCenter:233 …(+4)
- **Shape** (200) — BasicShape + Shape temel sınıfları, ShapeType enum · [ShapeType:15 ShapeCategory:31 IntersectionData:33 DrawShape:44 Action:55 …(+3)] 

## rendering
- **AxisAndGridRenderer** (175) — X/Y eksenleri, orijin, ızgara · [AxisAndGridRenderer:8] setup:7 draw:61 drawGrid:93
- **ConstraintHitTester** (642) — Kısıt ikonu konumu + hit-test (TEK kaynak) · [ConstraintHitTester:7] gripWorldXY:20 gripWorldXYf:59 constraintCircleOf:66 constraintTangentPoint:73 expandBoundsWithDimensions:109 constraintDimensionSegment:129 constraintAngleWedge:229 angleWedgeRadius:304 angleDisplayValueDeg:308 constraintIconAnchor:315 constraintDistanceEndpoints:421 isChamferOwnAngle:448 …(+7)
- **ConstraintRenderer** (476) — Kısıt ikonları / ölçü çizimi · [ConstraintRenderer:7] refersToHidden:13 groupRefersToHidden:17 drawConstraints:22 drawCoincidentIcon:382 drawHVIcon:398 drawTangentIcon:422 drawPointOnShapeIcon:438
- **DimensionLabelLayout** (332) — Ölçü etiketi otomatik yerleşimi · [DimensionLabelLayout:29] isLabeled:14 candidatesFor:30 overlapArea:87 pointInBox:95 segmentHitsBox:100 circleHitsBox:116 sampledCurveHitsBox:127 geometryHitsBox:146 boundsOf:176 labelBox:213 layout:225
- **Text7SegmentRenderer** (205) — 7-segment sayı çizimi · [Text7SegmentRenderer:7] drawTempLines:18 drawDigit:42 advanceFor:120 drawString:126 formatNumber:141 drawNumber:156 textWidth:163

## snap
- **SnapManager** (310) — Nokta snap + açı (45° ±5°) snap · [SnapManager:7] apply:4 applyImpl:15 computeGridSpacing:220

## storage
- **DxfExporter** (96) — DXF (R12 ASCII) dışa aktarma: çizgi/yay/daire/nokta, elips çokluçizgi; yardımcı geometri ve ölçüler hariç · num:9 pair:14 pair:15 deg:16 toDxf:23
- **HistoryManager** (85) — Geri al / ileri al yığınları · [HistoryState:10 HistoryBatch:25 HistoryManager:33] pushState:6 undo:16 redo:26 reset:36
- **JsonSerializer** (547) — save() / loadShapes() / validate() (dış dosya denetimi) · [JsonSerializer:8] masterCategoryToString:15 stringToMasterCategory:24 shapeTypeToString:31 stringToShapeType:45 save:57 loadShapes:189 validate:390
- **SessionRecorder** (395) — Oturum kaydı: sahneyi değiştiren JNI çağrıları dosyaya; ~8 MB'ta güvenli karede döndürür (session.part1.ssrec, parça başlığı durum taşır) (masaüstü oynatıcı: tests/solver_test/test_replay.cpp) · writeLine:25 writeState:34 writeHeader:103 rotate:127 setPath:140 setRotateBytes:145 rotateBytes:146 partIndex:147 setFingers:148 partPath:149 enabled:156 path:157 …(+9)
- **ShapeRepository** (1124) — create_*, findShapeAt, silme, temizleme, hit-test · [ShapeRepository:16] create_point:16 create_line:24 create_arc:35 create_ring:49 create_rect:59 create_polygon:80 create_ellipse:148 reloadGPU:160 isDerivedIntersectionPoint:181 hasAnyConstraintReferencing:189 promoteDerivedPoint:199 applyUserPointColor:259 hitPriorityRank:273 hitDistance:301 findShapeAt:330 nearerBody:422 nearestGripOf:432 gripsAtSamePoint:452 applySnapConstraints:477 bodyDistance:543 findShapeNearestBody:593 deleteSelected:616 selectInBox:704 selectWholeShape:734 translateOneShape:764 translateSelectedBy:801 translateSubgraphBy:837 translateOneShapeBy:845 toggleConstructionSelected:849 clearAllSelections:863 clearSelectionsExcept:869 formatShapeInfo:876 formatGripInfo:914 isGripPart:934 getSelectedShapeInfo:945 clear:960

## utils
- **DisplayFormat** (49) — Sayı gösterimi (ölçü biçimleri, niceRoundDown)
- **Geometry** (547) — Kesişim / geometri yardımcıları · [IntersectPoint:8 SceneBounds:14 Geometry:19] wrap360:10 tangencyTolerance:32 tangentCornerTolerance:37 clampTOnSegment:52 lineCircleTangentT:63 circleCircleTangentPoint:80 isPointOnArc:101 intersectLineLine:135 intersectLineArc:156 intersectArcArc:205 intersectLineRing:253 intersectRingRing:289 …(+5)
- **Lang** (26) — (görev tanımsız — tools/codemap_roles.txt'e ekle) · [Language:13] 
- **Utils** (118) — Shader yükleme, GL hata denetimi · [Utils:20] checkGlError:8 checkCompileErrors:14 loadShaderProgram:33 readShaderFromAssets:56

## java/com/ms/simplesketch
(Kotlin)
- **AppLanguage** (48) — (görev tanımsız — tools/codemap_roles.txt'e ekle) · uiCode:25 syncNative:28 showPicker:30
- **BugReport** (388) — Hata raporu: süreç başında çökme denetimi (session.alive + ApplicationExitInfo → session.prev.ssrec), ≡ → Hata Bildir (MARK + zip + FileProvider paylaşım); SimpleSketchApp · onCreate:31 recordingFile:85 prevRecordingFile:86 recordingPartFile:87 prevPartFile:88 onProcessStart:90 onActivityStarted:94 onActivityStopped:97 onActivityCreated:101 onActivityResumed:102 onActivityPaused:103 onActivitySaveInstanceState:104 onActivityDestroyed:105 writeAliveMarker:109 …(+12)
- **EditPopup** (71) — Boş tuvale basılı tutunca açılan menü: Geri Al, İleri Al, Seçileni Sil · show:18 px:21 button:30 refresh:48
- **FirstDrawingTutorial** (112) — "Deneyerek öğren" adımları: dikdörtgen + ölçü · tick:17 rectangleArmed:55 askRectangleTool:57 askLength:62 readScene:74 findLabel:92 shortNumber:105
- **GestureGuide** (293) — "Hareketler": animasyonlu hareket kartları (koddan çizilir) · show:34 dp:38 getItemCount:54 onCreateViewHolder:55 onBindViewHolder:70 showPage:90 onScrollStateChanged:98 draw:116 ramp:161 lerp:165 onDraw:167 grid:187 draw:192 zoom:201 …(+6)
- **IconHelp** (192) — Araç açıklamaları: uzun basma baloncuğu + üstteki ipucu satırı · styled:113 textFor:121 attachAll:131 dismiss:148 show:154 dp:158
- **MainActivity** (1906) — Ana UI: alt bar şeritleri, dokunma, diyaloglar, proje açma/temizleme, kısıt listesi paneli · run:128 onCreate:240 closeViewCard:313 closeEditPopup:314 startToolsTutorial:315 collect:321 worldToScreen:329 exitTool:330 finishTutorial:331 startTutorialFromDrawing:336 leaveTutorial:351 onSaveInstanceState:359 onConfigurationChanged:368 pushUiStateToNative:377 onPause:388 onResume:400 setupGLSurface:411 setupBottomBarLayout:424 isRulerEnabled:452 showRuler:454 hintsEnabled:469 setHintsEnabled:471 updateToolHint:476 applyPanelLayout:484 setupModeButtons:512 setupEditButtons:551 setupShapeButtons:626 onConstructionButton:658 setConstructionMode:669 showPolygonSidesDialog:678 setupConstraintButtons:717 setupViewCard:789 showViewCard:838 addViewRow:850 addViewToggle:875 addConstraintButton:881 addPanelButton:888 setupDimensionButtons:911 setupMenuButton:943 showHelpMenu:992 valueDialogOpen:1015 setupTouchHandler:1017 checkConstraintWarning:1190 afterValueDialogApplied:1202 colorCoordinates:1217 paint:1218 checkSelectedShapeInfo:1227 checkPendingDimensionRequest:1243 valueOrExact:1265 acceptDecimalInput:1268 MaterialAlertDialogBuilder:1282 showRotateDialog:1312 label:1333 showDimensionValueDialog:1365 checkPendingFixedPointRequest:1438 showFixedPointDialog:1447 loadFromIntent:1501 leaveAfterFailedOpen:1552 onClearRequested:1561 clearToNewDrawing:1590 restoreAfterProcessDeath:1600 showToast:1619 setMode:1628 twoFingersMovedBeyondSlop:1643 exitToSelectMode:1657 setupConstraintListPanel:1674 parseConstraintRows:1705 constraintIconRes:1716 dp:1741 rebuildConstraintList:1743 …(+12)
- **NativeLib** (187) — JNI bildirimleri + MyGLRenderer · onSurfaceCreated:146 onSurfaceChanged:164 onDrawFrame:170 onScale:176 onScaleBegin:181 onScaleEnd:185
- **ProjectManager** (140) — Proje/dosya işlemleri (SAF, autoSave) · saveToUri:35 readTextFromUri:54 loadFromUri:73 loadAutosave:83 autoSave:96 getTrackedUris:128 addTrackedUri:130 removeTrackedUri:132 getUriDisplayName:134
- **ProjectPickerActivity** (412) — Açılış ekranı (Yeni Çizim, kayıtlı projeler, taslak kartı) · onCreate:62 maybeShowHelpOnFirstLaunch:96 startTutorial:109 onResume:113 setupDraftCard:126 refreshDraftCard:139 resumeDraft:148 onNewDrawingClicked:153 showDraftMenu:171 showDeleteDraftDialog:179 onSaveInstanceState:194 onRestoreInstanceState:202 refreshProjectList:209 startDrawing:217 …(+15)
- **ProjectStore** (292) — Proje deposu (liste, küçük resim, meta) · trackedUris:40 add:45 remove:49 replace:54 write:62 prefs:66 info:76 query:93 fileNameFromUri:125 displayName:128 treeDocumentUriFor:145 renameChangesUri:170 parentFolderUri:175 rename:191 …(+10)
- **RulerView** (182) — Kenar cetveli (üst X, sol Y) + eksen adları X / Y (yalnız gösterge, görünüm native getRulerView) · worldToScreen:66 update:70 onDraw:79 drawAxisNames:103 drawAxis:117 subdivisions:172 format:178
- **SketchDialogs** (222) — Tek diyalog / açılır menü stili (koyu blueprint, gece/gündüz bağımsız): builder, popupMenu, EditText/CheckBox/etiket renkleri, tehlikeli düğme · builder:41 showHelp:48 px:52 option:56 showAbout:89 showLicenses:134 asset:138 licenseText:159 popupMenu:190 label:193 styleEditText:200 styleCheckBox:211 markDanger:219
- **ToolStrip** (70) — Kayan araç şeridi (≥56dp slotlar) · onMeasure:41
- **ToolsTutorial** (148) — "Yardımcı araçlar" alıştırması: cetvel, ızgara, snap, ortho, basılı tutup geri alma ve silme · straight:17 touches:18 tick:32 askHold:87 ready:93 at:112 roomAround:115 clearance:119 segmentDistance:127 readLines:134
- **Tutorial** (291) — Rehberlerin ortak altyapısı: görev kartı, ✓ geçişi, hedef halkası/parmak katmanı · closeViewCard:53 closeEditPopup:54 startToolsTutorial:55 worldToScreen:58 exitTool:59 finishTutorial:60 run:83 start:87 resume:125 pause:126 nextStep:131 cardBackground:138 tickIfActive:149 fill:170 …(+7)

## Testler (tests/solver_test/)
Çalıştırma: `cd tests/solver_test && ./build_and_run.sh` · ASan `./build_and_run_asan.sh` · tek test `./test_solver --only test_adi`. Test eklemek: ilgili konu dosyasında işlevi yaz + `RUN(test_adi);` kaydı.
- **gl_stub.cpp** (34 satır)
- **main.cpp** (171 satır)
- **test_constraints.cpp** (1951 satır, 67 test) — örnek: test_horizontal_vertical test_has_axis_pinned_grip test_dragging_point_on_shape_grip_slides_cleanly test_remove_constraint_invalid_index test_body_drag_does_not_break_axis_pin 
- **test_copy_tools.cpp** (3364 satır, 98 test) — örnek: test_equal_radius_pair_unaffected_by_array_of_one_member test_lug_plate_mirror_and_outward_offset test_mirror_ring test_array_ring test_equal_length_pair_unaffected_by_array_of_one_member 
- **test_dimensions_angles.cpp** (2939 satır, 92 test) — örnek: test_parallel_equal_length test_angle_line_line test_triangle_two_45_angles_then_origin_pin test_fully_constrained_flags test_large_dimension_edit_steps_to_solution 
- **test_drag_solver.cpp** (1212 satır, 30 test) — örnek: test_kitchen_sink_with_new_constraint_types test_shrink_preference_does_not_block_legitimate_growth test_rejected_drag_frame_changes_nothing test_kitchen_sink_everything_together test_drag_guard_does_not_block_underconstrained_shapes 
- **test_draw_primitives.cpp** (869 satır, 30 test) — örnek: test_polygon_triangle_edge_body_drag_smooth test_polygon_rejects_tiny_radius test_ellipse_center_follows_coincident_line_endpoint test_translate_selected_by_moves_only_selected_shapes test_polygon_can_be_dragged_by_its_edge 
- **test_dxf.cpp** (389 satır, 7 test) — örnek: test_dxf_export_geometry_exact test_dxf_export_arc_drawn_clockwise test_dxf_export_ellipse_chord_tolerance test_dxf_roundtrip_all_constraint_types test_dxf_roundtrip_large_coordinates 
- **test_fillet_chamfer.cpp** (2336 satır, 73 test) — örnek: test_fillet_keeps_corner_dimensions_on_virtual_corner test_fillet_gapped_lines_variants test_copy_tools_work_on_chamfer_line test_without_the_radius_dimension_the_fillet_arcs_balloon test_chamfer_display_on_obtuse_corner 
- **test_fuzz_ui.cpp** (1317 satır, 16 test) — örnek: test_fuzz_ui_0 test_fuzz_ui_3 test_fuzz_ui_6 test_meta_ui_1 test_meta_ui_4 
- **test_mechanisms.cpp** (10115 satır, 58 test) — örnek: test_four_bar_linkage_drag_full_turn test_peaucellier_linkage_drag test_klann_leg_drag test_swing_arm_roller_cam_drag test_parallel_ruler_two_stage_drag 
- **test_misc.cpp** (901 satır, 25 test) — örnek: test_deleting_shape_cleans_up_new_constraint_types test_load_can_resolve_constraints_once_on_open test_constraint_list_set_all_hidden test_ordinary_tangency_icon_still_shows test_whole_shape_constraint_picks_the_body_under_the_finger 
- **test_part_drawings.cpp** (1099 satır, 21 test) — örnek: test_flange_plate_builds_fully_constrained test_curved_slot_internal_tangents test_tension_arm_fixed_point_line_circle_intersection test_fully_constrained_hexagon_does_not_budge_when_dragged test_undimensioned_tilted_slot_rejected_before_radii_vanish 
- **test_plateau.cpp** (201 satır, 2 test) — örnek: test_plateau_analysis test_radius_plateau_seed4_is_polished 
- **test_rail_profile.cpp** (365 satır, 13 test) — örnek: test_angled_joint_slides_along_rail_without_flipping test_point_on_shape_fixed_point_free_rail_accepted test_rail_profile_builds_closed_and_dimensioned test_rail_profile_joint_slides_along_rail test_anchored_rail_profile_height_is_still_a_free_dof 
- **test_replay.cpp** (519 satır, 4 test) — örnek: test_replay_roundtrip test_replay_mark test_replay_rotation test_replay_file 
- **test_selection_snap.cpp** (1922 satır, 61 test) — örnek: test_intersection_exactly_at_segment_endpoint_not_dropped test_arc_tool_snap_auto_constraints test_grid_snap_disabled_leaves_position_untouched test_promoted_point_survives_recalc_without_dangling test_rejected_constraint_still_leaves_point_promoted 
- **test_symmetry.cpp** (542 satır, 19 test) — örnek: test_pcd_flange_point_on_circle_symmetry test_symmetric_closed_profile_holds_all_joints test_symmetric_line_ends_about_x_axis test_symmetric_free_axis_is_itself_a_degree_of_freedom test_symmetric_duplicate_rejected_in_both_orders 
- **test_trim_extend.cpp** (1578 satır, 57 test) — örnek: test_slot_trim_produces_two_lines_and_two_arcs test_trim_without_intersection_deletes_whole test_two_trimmed_circles_stay_joined test_extend_undo_restores test_fillet_works_on_extend_welded_corner 
- **test_ui_modes.cpp** (1425 satır, 50 test) — örnek: test_ui_draw_line_rect_circle test_ui_fillet_and_chamfer test_fuzz_found_arc_end_saved_on_circle test_fuzz_found_rejected_distance_restores_joint_side test_meta_found_seed34_fillet_keeps_corner_distance 
- **dxf_roundtrip.h** (446 satır)
- **proto_two_layer.h** (240 satır)
- **test_common.h** (1050 satır)
- **ui_session.h** (226 satır)

## Diğer
- `CONTEXT.md` (kısa çekirdek) · `docs/` (arşiv: history, drawings, emulator-recipe) · `tools/` (gen_codemap.sh, split_context.py) · `app/src/main/assets/shaders/` (GLSL)
