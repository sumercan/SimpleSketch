# CODEMAP — dosya haritası (OTOMATİK ÜRETİLİR: `bash tools/gen_codemap.sh > CODEMAP.md`)

Her satır: `modül (satır sayısı)` — görev; sonra `ad:satır` biçiminde üst düzey tanımlar (.cpp/.kt'den fonksiyonlar, .h'den sınıflar). Satır numarası için `grep -n` ile doğrula. Görevler `tools/codemap_roles.txt`'te.


## cpp
- **ShapeBox** (791) — Veri sahibi (shapes, points, bodies, kısıt listeleri, geri-al durumu) + ince cephe; mantık modüllere delege · [ShapeBox:26] create_point:37 create_line:41 create_arc:45 create_ring:50 create_rect:54 create_polygon:58 create_ellipse:62 reloadGPU:66 findShapeAt:70 findShapeNearestBody:74 deleteSelected:78 toggleConstructionSelected:82 setShowConstruction:86 selectInBox:94 translateSelectedBy:98 clearAllSelections:102 clearSelectionsExcept:106 isDerivedIntersectionPoint:110 promoteDerivedPoint:114 hasAnyConstraintReferencing:118 getSelectedShapeInfo:122 clear:126 save:132 load:136 pushState:150 undo:157 redo:162 consumeConstraintWarning:167 trimAt:177 extendAt:187 restoreSceneFrom:195 releaseConstraintsForEndpointMove:205 runCornerToolGuarded:216 runCornerToolGuardedFn:236 filletAt:241 chamferAt:248 offsetAt:255 mirrorAt:259 mirrorProfileAt:263 arrayAt:267 …(+50)
- **native-lib** (705) — JNI köprüsü (Kotlin ↔ C++): çizim, kısıt, diyalog, dosya · getShapeBox:40

## constraints
- **ConstraintList** (271) — Kısıtlama listesi paneli verisi · [ConstraintList:29] shapeName:10 gripName:27 shapeGrip:40 gripLabel:47 axisName:51 num:60 typeInfo:71 labelFor:92 labelForGroup:138 sanitize:155 describe:160 setHidden:179 …(+3)
- **ConstraintTypes** (156) — GeometricConstraintType / CoincidentMasterCategory enum'ları, GeometricConstraint, CoincidentGroup · [IntersectionRecord:8 CoincidentMasterCategory:14 GeometricConstraintType:17 GeometricConstraint:43 CoincidentGroup:141] 

## constraints/solver
- **ConstraintResiduals** (885) — ★ Kısıt DENKLEMLERİ (evalResiduals, readGripXY) — yeni kısıt tipi denklemi buraya · axisReference:21 groupLinksEnd:39 pointOnShapeLinksEnd:58 linePivotIsStart:67 isTJoint:81 evalResiduals:86
- **ConstraintSolver** (3584) — Alt-graf, DOF kanalları, LM iterasyonu, commit/ret, recalculateAll, tam kısıtlılık bayrakları · [ConstraintSystem:15 ConstraintSolver:106] isCircleLike:20 channelCountFor:25 liveChannel:67 frozenLineLen:95 gripChannels:101 readChannel:120 readGripXY:131 collectSubgraph:164 isDragChannelFixed:200 buildUnknownVector:227 snapshotSubgraph:377 restoreSubgraph:386 collectSlotPairs:424 choleskySolve:478 solveLinearSystemN:511 conjugateGradientSolve:547 buildJacobianColoring:617 solveConstraints:683 commitConstraintSystem:965 subgraphSpan:1036 polishNearTangentLineArcJoints:1048 lineArcJointCandidates:1139 measureLineArcJointSide:1166 moveLineArcJointToSide:1192 lineArcJointsOffSide:1233 recordLineArcJointSides:1251 recordJointSides:1266 settleLineArcJointSides:1282 snapshotSubgraphPublic:1313 restoreSubgraphPublic:1314 settleNearTangentJoints:1315 solveConsistentOrReject:1355 hardResidualL2:1376 gaussNewtonPolish:1383 solveAndCommitOrReject:1461 subgraphSpan:1647 shapesSpan:1648 warnIfInconsistent:1689 dragFirstPassConverged:1705 dragSecondPass:1711 …(+27)
- **DragSolver** (1375) — İki katmanlı sürükleme çözücüsü (solveFrame), SS_DRAGSTATS sayaçları · [DragSolver:29] stats:20 resetStats:21 clampChannels:26 sparseJacobian:192 solvePhase:247 runPhase:551 objectiveAt:572 flog:587 flogOn:588 solveFrame:614

## constraints/types
- **AngleConstraint** (644) — Açı kısıtı: ekleme, doğrulama, yön, menteşe (pivot) · [AngleConstraint:9] isAngleLocked:14 rotationNeededForValue:29 pickLeastMotionValue:44 pivotAwayVector:62 axisHingeByPin:74 currentLineAxisAngleDeg:85 currentLineLineAngleDeg:102 linesFormNoCorner:114 displayLineLineAngleDeg:134 angleText:139 editPolarStepAngle:153 addAngleFromUser:237 …(+3)
- **CoincidentConstraint** (754) — Çakışık gruplar, orijin/eksen pini, grip konumu, rootSide · [CoincidentConstraint:10] hasHardPositionPin:15 getFixedPointTarget:26 getGripPosition:35 getAllGripRefs:54 getAllGripPositions:84 hasAxisPinnedGrip:90 isBodyDragBlockedByPin:101 projectBodyDragOntoPinnedAxis:107 gripPinCategory:136 findGroupFor:143 coincidentCluster:153 addCoincident:166 linkCoincident:350 dropRedundantPointOnShape:414 weldTangentCorners:432 addCoincidentToAxis:476 removeConstraintsFor:646 removeCoincidentGroupAt:673
- **DimensionalConstraints** (638) — Uzunluk / Yarıçap / Mesafe / Sabit Nokta ekleme, ölçü düzenleme · [DimensionalConstraints:10] addWithContinuationOnce:29 addWithContinuation:69 retryWithChamfersRelaxed:83 stepToValue:163 addLength:204 addRadius:211 addEllipseAxis:218 addDistance:227 isRadiusLocked:241 lineEndIsFree:253 preStretchFreeEnd:262 solveWithMidpointPinned:278 …(+6)
- **GeometricConstraints** (770) — Yatay / Dikey / Paralel / Eş Uzunluk / Teğet / Simetri vb. ekleme · [GeometricConstraints:8] getCircleData:12 setCircleRadius:25 setCircleCenter:31 hasGeometricConstraint:37 hasGeometricConstraintPair:44 removeGeometricConstraintAt:52 rotateLineAboutMid:67 rotateThenSolveOrReject:84 approachAxisDirection:103 addHorizontal:133 addVertical:161 solveGuardedOrReject:206 solvePairOrReject:224 rotateToParallel:249 addParallel:255 isRadiusShape:278 addEqualLength:283 addEqualRadius:303 addConcentric:319 addSymmetric:341 subgraphSpanOf:489 maxChannelShift:525 tangentPeerPairs:589 peerDistances:598 collapsedPeerPairs:611 addTangent:625
- **PointOnShapeConstraint** (220) — Nokta Şekil Üzerinde kısıtı · [PointOnShapeConstraint:8] addPointOnShape:10

## core
- **GLES_Renderer** (2113) — Kamera/GL döngüsü, handleTouch yönlendirmesi, mod yönetimi, ölçü/sabit-nokta/döndür-ölçekle diyalog köprüsü · [DrawMode:23 GLESRenderer:57] onSurfaceCreated:50 setupAxes:77 drawAxes:81 drawBoxSelectPreview:89 onSurfaceChanged:132 zoomToFit:157 resetView:204 updateViewMatrix:211 screenToWorld:217 handleTouch:226 cancelActiveGesture:441 isIdleForRecording:448 deselectAll:484 handleZoom:492 setMode:502 onSceneReplaced:559 setDrawShape:621 setPolygonSides:626 consumeConstraintWarning:631 hasPendingDimensionRequest:638 getPendingDimensionDefaultValue:643 getPendingDimensionTitle:648 isPendingScaleRequest:678 isPendingRotateRequest:683 applyRotateValue:690 applyScaleValue:699 updateDialogHighlight:710 applyDimensionValue:740 cancelDimensionRequest:748 hasPendingFixedPointRequest:771 getPendingFixedPointDefaultX:776 getPendingFixedPointDefaultY:781 getPendingFixedPointLabel:786 applyFixedPointValue:792 cancelFixedPointRequest:801 hitTestDimensionAt:808 beginDimensionDrag:855 updateDimensionDrag:861 endDimensionDrag:932 beginDimensionEdit:938 …(+5)
- **ModeDispatcher** (1610) — Dokunma modu işleyicileri (kısıt, ölçü, düzenleme araçları) + processPendingUpdates · [ModeDispatcher:11] findNearestGripSkippingBodies:32 overlapInfo:75 cycleOverlappingPick:81 announceOverlap:96 preferOverlapping:104 findNearestBodyHit:116 handleBoxSelectMode:152 handleIntersectionMode:180 translateConstructionPolygonWith:229 processPendingUpdates:247 handleCoincidentMode:409 handleGeometricConstraintMode:582 handlePairConstraintMode:597 handleFixedPointMode:644 handleDimensionShapeMode:668 handleDimensionPairMode:706 handleLengthMode:787 handleAngleMode:882 resolveTrimTarget:957 handleTrimMode:963 resolveExtendTarget:992 handleExtendMode:1000 handleFilletMode:1030 handleChamferMode:1078 handleOffsetMode:1119 handleSymmetricMode:1148 handleMirrorMode:1233 handleArrayMode:1297 isBodyPart:1338 handleRotateMode:1346 handleScaleMode:1403 handlePointOnShapeMode:1465 handleDeleteConstraintMode:1501
- **SceneLock** (28) — Sahne kilidi (render / dokunma iş parçacığı eşgüdümü)

## drawing
- **DrawingManager** (376) — Aktif çizim aracını tutan orkestratör · [TouchEvent:21 DrawingManager:26] setDrawShape:16 setPolygonSides:52 handleDrawTouch:56 commitSnap:120 previewWillBeGrip:148 idleForRecording:153 cancelDraw:161 onSceneReplaced:169 drawSnapIndicator:178 drawPreview:263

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
- **ArrayTool** (537) — Dizi (kapalı profil / açık zincir, tek çözüm) · [ArrayTool:10] arrayGrips:12 isProfileShape:24 endPosition:30 partSize:35 createCopy:43 closedProfile:68 hasTangentBetween:96 connectedChain:104 profileParts:138 isArrayMember:203 linkArcEndsToNeighbourArrays:221 snapStepToNeighbourArray:276 …(+3)
- **ChamferTool** (218) — Pah · [ChamferTool:8] chamferAt:13
- **CornerArtifacts** (411) — Sanal köşe + pah/yuvarlat artefaktları · [CornerArtifacts:17] findFilletArc:9 findFilletArcsForLine:19 findChamferLinesForLine:29 findChamferLine:46 chamferDisplay:64 findVirtualCornersForLine:101 gapCornerMovesWeldedEnd:118 preserveVirtualCorner:148
- **ExtendTool** (341) — Uzat · [ExtendTool:9] sceneReach:9 releaseConstraintsForEndpointMove:33 boundaryAsLine:142 boundaryAsCircle:147 lineCircleNearest:153 acceptIfClose:168 refineExtendPointOnLine:173 refineExtendPointOnCircle:189 extendAt:208
- **FilletTool** (608) — Yuvarlat · [FilletTool:8] describe:49 closestOnCarrier:73 generateLoci:93 intersectLoci:105 wrap2Pi:139 keptSideIsUsable:142 cyclicToArc:171 removedGripFor:216 trimToTangentPoint:233 filletGeneric:295 filletAt:437
- **IntersectionManager** (224) — Kesişim noktası kayıtları · [IntersectionManager:9] addIntersection:10 deleteRecordPoints:98 removeIntersectionsOf:128 removeRecordsContaining:141 clearIntersectionPointsOf:163 recalcIntersectionsOf:170
- **MirrorTool** (328) — Aynala · [MirrorTool:10] linkMirrorCopy:22 isJoinable:43 mirroredEnd:49 partSpan:54 mirrorPartnerOf:62 tangentBetween:70 dropLineEndSymmetry:77 closeMirrorJoints:84 closeAxisJoints:117 discardShape:148 buildReflect:163 mirrorAt:195 …(+2)
- **OffsetTool** (508) — Öteleme · [OffsetTool:8] tailGrip:39 headGrip:40 isChainShape:42 neighborAt:45 gripPos:60 travelTangent:68 offsetEnd:95 setLineEnd:111 setArcEnd:116 carrierOf:125 intersectCarriers:137 wrapTwoPi:163 …(+2)
- **RotateTool** (337) — Döndür · [RotateTool:8] polarGrips:16 linkToPivot:34 linkPolar:58 rotatedCopy:111 rotateAt:147
- **ScaleTool** (176) — Ölçekle · [ScaleTool:8] scaleAt:11 scaleProfileInPlace:59
- **TrimTool** (609) — Kırp · [TrimTool:10] trimWrap2Pi:9 trimParamOf:15 collectEndpointGripsAt:35 collectJoinCluster:56 pointLiesOnShape:82 mirroredAbout:109 addSymmetryLike:126 transferSymmetryToOppositeEnds:138 addCutEndSymmetry:169 trimAt:188

## input
- **InputHandler** (368) — Dokunma / jest durumu · [PendingUpdate:12 InputHandler:19] handlePan:13 handleZoom:45 handleMove:75 cancel:251

## primitives
- **Arc** (651) — Yay şekli · [Basic_Arc:11 Arc:60] isAngleInArc:12 initGPU:80 setupGPU:122 clearGPU:127 draw:132 hitTest:145 updateGeometry:181 setupGPU:295 clearGPU:304 draw:314 hitTest:323 updateFromGrip:363 …(+9)
- **Ellipse** (340) — Elips şekli (eksen kilitleri; kısıt desteği yok) · [Basic_Ellipse:14 Ellipse:30] initGPU:25 setupGPU:62 clearGPU:64 draw:68 hitTest:81 updateGeometry:97 setupGPU:154 clearGPU:161 draw:168 hitTest:176 updateFromGrip:208 toJson:235 …(+3)
- **Line** (381) — Çizgi şekli · [Basic_Line:11 Line:27] initGPU:23 clearGPU:63 setupGPU:68 draw:73 updateGeometry:82 hitTest:113 setupGPU:169 clearGPU:175 draw:182 updateGrip:188 hitTest:206 updateFromGrip:240 …(+4)
- **Point** (237) — Nokta şekli · [Basic_Point:13 Point:30] initGPU:21 setupGPU:51 clearGPU:56 draw:61 updatePosition:75 hitTest:91 setupGPU:124 clearGPU:128 draw:133 hitTest:137 updateFromGrip:145 toJson:154 …(+3)
- **Ring** (335) — Daire (halka) şekli (`radius` public, merkez getCenterX/Y) · [Basic_Ring:11 Ring:26] initGPU:26 setupGPU:75 clearGPU:80 draw:85 hitTest:96 updateGeometry:114 setupGPU:177 clearGPU:182 draw:188 hitTest:193 updateFromGrip:217 setRadiusKeepingCenter:233 …(+4)
- **Shape** (200) — BasicShape + Shape temel sınıfları, ShapeType enum · [ShapeType:15 ShapeCategory:31 IntersectionData:33 DrawShape:44 Action:55 …(+3)] 

## rendering
- **AxisAndGridRenderer** (162) — X/Y eksenleri, orijin, ızgara · [AxisAndGridRenderer:8] setup:6 draw:56 drawGrid:81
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
- **SessionRecorder** (394) — Oturum kaydı: sahneyi değiştiren JNI çağrıları dosyaya; ~8 MB'ta güvenli karede döndürür (session.part1.ssrec, parça başlığı durum taşır) (masaüstü oynatıcı: tests/solver_test/test_replay.cpp) · writeLine:25 writeState:34 writeHeader:103 rotate:126 setPath:139 setRotateBytes:144 rotateBytes:145 partIndex:146 setFingers:147 partPath:148 enabled:155 path:156 …(+9)
- **ShapeRepository** (1123) — create_*, findShapeAt, silme, temizleme, hit-test · [ShapeRepository:16] create_point:15 create_line:23 create_arc:34 create_ring:48 create_rect:58 create_polygon:79 create_ellipse:147 reloadGPU:159 isDerivedIntersectionPoint:180 hasAnyConstraintReferencing:188 promoteDerivedPoint:198 applyUserPointColor:258 hitPriorityRank:272 hitDistance:300 findShapeAt:329 nearerBody:421 nearestGripOf:431 gripsAtSamePoint:451 applySnapConstraints:476 bodyDistance:542 findShapeNearestBody:592 deleteSelected:615 selectInBox:703 selectWholeShape:733 translateOneShape:763 translateSelectedBy:800 translateSubgraphBy:836 translateOneShapeBy:844 toggleConstructionSelected:848 clearAllSelections:862 clearSelectionsExcept:868 formatShapeInfo:875 formatGripInfo:913 isGripPart:933 getSelectedShapeInfo:944 clear:959

## utils
- **DisplayFormat** (49) — Sayı gösterimi (ölçü biçimleri, niceRoundDown)
- **Geometry** (547) — Kesişim / geometri yardımcıları · [IntersectPoint:8 SceneBounds:14 Geometry:19] wrap360:10 tangencyTolerance:32 tangentCornerTolerance:37 clampTOnSegment:52 lineCircleTangentT:63 circleCircleTangentPoint:80 isPointOnArc:101 intersectLineLine:135 intersectLineArc:156 intersectArcArc:205 intersectLineRing:253 intersectRingRing:289 …(+5)
- **Utils** (118) — Shader yükleme, GL hata denetimi · [Utils:20] checkGlError:8 checkCompileErrors:14 loadShaderProgram:33 readShaderFromAssets:56

## java/com/ms/simplesketch
(Kotlin)
- **BugReport** (386) — Hata raporu: süreç başında çökme denetimi (session.alive + ApplicationExitInfo → session.prev.ssrec), ≡ → Hata Bildir (MARK + zip + FileProvider paylaşım); SimpleSketchApp · onCreate:31 recordingFile:84 prevRecordingFile:85 recordingPartFile:86 prevPartFile:87 onProcessStart:89 onActivityStarted:93 onActivityStopped:96 onActivityCreated:100 onActivityResumed:101 onActivityPaused:102 onActivitySaveInstanceState:103 onActivityDestroyed:104 writeAliveMarker:108 …(+12)
- **IconHelp** (171) — Kısıt ikon açıklamaları (uzun basınca) · textFor:102 attachAll:110 dismiss:127 show:133 dp:137
- **MainActivity** (1596) — Ana UI: alt bar şeritleri, dokunma, diyaloglar, proje açma/temizleme, kısıt listesi paneli · run:103 onCreate:195 onSaveInstanceState:232 onConfigurationChanged:241 pushUiStateToNative:250 onPause:260 onResume:271 setupGLSurface:281 setupBottomBarLayout:291 applyPanelLayout:303 setupModeButtons:325 setupEditButtons:364 setupShapeButtons:439 showPolygonSidesDialog:467 setupConstraintButtons:505 addConstraintButton:621 addPanelButton:628 setupDimensionButtons:651 setupMenuButton:683 setupTouchHandler:746 checkConstraintWarning:906 afterValueDialogApplied:918 checkSelectedShapeInfo:932 checkPendingDimensionRequest:948 valueOrExact:970 acceptDecimalInput:973 MaterialAlertDialogBuilder:987 showRotateDialog:1016 label:1037 showDimensionValueDialog:1069 checkPendingFixedPointRequest:1141 showFixedPointDialog:1150 loadFromIntent:1204 leaveAfterFailedOpen:1255 onClearRequested:1264 clearToNewDrawing:1293 restoreAfterProcessDeath:1303 showToast:1322 setMode:1331 twoFingersMovedBeyondSlop:1344 exitToSelectMode:1358 setupConstraintListPanel:1376 parseConstraintRows:1407 constraintIconRes:1418 dp:1443 rebuildConstraintList:1445 setupBackHandling:1532 handleOnBackPressed:1534 hidePanels:1550 clearActiveButton:1557 setActiveButton:1562 setActiveShapeButton:1567 setActiveToolButton:1577 syncToolHighlight:1585 setActiveConstraintButton:1593 setActiveDimensionButton:1594 setActiveEditButton:1595
- **NativeLib** (168) — JNI bildirimleri + MyGLRenderer · onSurfaceCreated:130 onSurfaceChanged:148 onDrawFrame:152 onScale:157 onScaleBegin:162 onScaleEnd:166
- **ProjectManager** (140) — Proje/dosya işlemleri (SAF, autoSave) · saveToUri:35 readTextFromUri:54 loadFromUri:73 loadAutosave:83 autoSave:96 getTrackedUris:128 addTrackedUri:130 removeTrackedUri:132 getUriDisplayName:134
- **ProjectPickerActivity** (431) — Açılış ekranı (Yeni Çizim, kayıtlı projeler, taslak kartı) · onCreate:62 maybeShowHelpOnFirstLaunch:92 showHelpDialog:99 onResume:133 setupDraftCard:146 refreshDraftCard:159 resumeDraft:168 onNewDrawingClicked:173 showDraftMenu:191 showDeleteDraftDialog:199 onSaveInstanceState:214 onRestoreInstanceState:222 refreshProjectList:229 startDrawing:237 …(+15)
- **ProjectStore** (284) — Proje deposu (liste, küçük resim, meta) · trackedUris:40 add:45 remove:49 replace:54 write:62 prefs:66 info:76 query:93 fileNameFromUri:125 displayName:128 treeDocumentUriFor:145 renameChangesUri:170 parentFolderUri:175 rename:191 …(+9)
- **SketchDialogs** (62) — Tek diyalog / açılır menü stili (koyu blueprint, gece/gündüz bağımsız): builder, popupMenu, EditText/CheckBox/etiket renkleri, tehlikeli düğme · builder:26 popupMenu:30 label:33 styleEditText:40 styleCheckBox:51 markDanger:59
- **ToolStrip** (70) — Kayan araç şeridi (≥56dp slotlar) · onMeasure:41

## Testler (tests/solver_test/)
Çalıştırma: `cd tests/solver_test && ./build_and_run.sh` · ASan `./build_and_run_asan.sh` · tek test `./test_solver --only test_adi`. Test eklemek: ilgili konu dosyasında işlevi yaz + `RUN(test_adi);` kaydı.
- **gl_stub.cpp** (34 satır)
- **main.cpp** (153 satır)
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
- **test_replay.cpp** (515 satır, 4 test) — örnek: test_replay_roundtrip test_replay_mark test_replay_rotation test_replay_file 
- **test_selection_snap.cpp** (1881 satır, 60 test) — örnek: test_intersection_exactly_at_segment_endpoint_not_dropped test_arc_tool_snap_auto_constraints test_grid_snap_disabled_leaves_position_untouched test_no_duplicate_intersection_at_promoted_point test_panel_shows_only_position_for_line_endpoint 
- **test_symmetry.cpp** (542 satır, 19 test) — örnek: test_pcd_flange_point_on_circle_symmetry test_symmetric_closed_profile_holds_all_joints test_symmetric_line_ends_about_x_axis test_symmetric_free_axis_is_itself_a_degree_of_freedom test_symmetric_duplicate_rejected_in_both_orders 
- **test_trim_extend.cpp** (1578 satır, 57 test) — örnek: test_slot_trim_produces_two_lines_and_two_arcs test_trim_without_intersection_deletes_whole test_two_trimmed_circles_stay_joined test_extend_undo_restores test_fillet_works_on_extend_welded_corner 
- **test_ui_modes.cpp** (1331 satır, 46 test) — örnek: test_ui_draw_line_rect_circle test_ui_mirror_and_symmetric test_fuzz_found_redundant_point_on_shape_dropped_live test_fuzz_found_rejected_distance_restores_joint_side test_meta_found_seed45_overlap_pick 
- **dxf_roundtrip.h** (437 satır)
- **proto_two_layer.h** (240 satır)
- **test_common.h** (1050 satır)
- **ui_session.h** (226 satır)

## Diğer
- `CONTEXT.md` (kısa çekirdek) · `docs/` (arşiv: history, drawings, emulator-recipe) · `tools/` (gen_codemap.sh, split_context.py) · `app/src/main/assets/shaders/` (GLSL)
