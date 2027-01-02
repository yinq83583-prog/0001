param([Parameter(Mandatory=$true)][string]$Exe)
$ErrorActionPreference = 'Stop'
if (-not [Environment]::UserInteractive) {
    Write-Host 'Workspace GUI smoke: NOT RUN (Windows runner has no interactive desktop)'
    throw 'Simplified Chinese GUI validation requires an interactive Windows runner'
}
if (-not (Test-Path -LiteralPath $Exe -PathType Leaf)) { throw "Missing GUI executable: $Exe" }
$exePath = (Resolve-Path -LiteralPath $Exe).Path
$data = Join-Path $env:RUNNER_TEMP ("entropy-workspace-" + [Guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Path $data | Out-Null
$env:ENTROPY_WORKSPACE_GUI_SMOKE = '1'
# Closed base tetrahedron plus a separate elevated tetrahedron in the same STL.
# The elevated region is a deliberate unsupported test island (not a user model).
$env:ENTROPY_WORKSPACE_SMOKE_MODEL = Join-Path $data 'workspace-smoke.stl'
@'
solid workspace_smoke
facet normal 0 0 -1
outer loop
vertex 0 0 0
vertex 0 20 0
vertex 20 0 0
endloop
endfacet
facet normal 0 -1 0
outer loop
vertex 0 0 0
vertex 20 0 0
vertex 0 0 20
endloop
endfacet
facet normal -1 0 0
outer loop
vertex 0 0 0
vertex 0 0 20
vertex 0 20 0
endloop
endfacet
facet normal 0.57735 0.57735 0.57735
outer loop
vertex 20 0 0
vertex 0 20 0
vertex 0 0 20
endloop
endfacet
facet normal 0 0 -1
outer loop
vertex 25 0 5
vertex 25 5 5
vertex 30 0 5
endloop
endfacet
facet normal 0 -1 0
outer loop
vertex 25 0 5
vertex 30 0 5
vertex 25 0 10
endloop
endfacet
facet normal -1 0 0
outer loop
vertex 25 0 5
vertex 25 0 10
vertex 25 5 5
endloop
endfacet
facet normal 0.57735 0.57735 0.57735
outer loop
vertex 30 0 5
vertex 25 5 5
vertex 25 0 10
endloop
endfacet
endsolid workspace_smoke
'@ | Set-Content -LiteralPath $env:ENTROPY_WORKSPACE_SMOKE_MODEL -Encoding ascii
# GitHub's display driver could not initialize GL in Build 54/55, even
# on a visible canvas. Use the signed official MSYS2 Mesa software GL
# package in an isolated fixture only. The real release is never modified.
$originalPath = $env:PATH
$mesaFixture = Join-Path $env:RUNNER_TEMP ("entropy-mesa-" + [Guid]::NewGuid().ToString("N"))
$mesaBin = 'C:\msys64\ucrt64\bin'
$msysBash = 'C:\msys64\usr\bin\bash.exe'
if (Test-Path -LiteralPath $msysBash) {
    try {
        if (-not (Test-Path -LiteralPath (Join-Path $mesaBin 'opengl32.dll'))) {
            & $msysBash -lc 'pacman -Sy --noconfirm --needed mingw-w64-ucrt-x86_64-mesa'
            if ($LASTEXITCODE -ne 0) { throw "MSYS2 Mesa package install returned $LASTEXITCODE" }
        }
        if (Test-Path -LiteralPath (Join-Path $mesaBin 'opengl32.dll')) {
            Copy-Item -LiteralPath (Split-Path $exePath) -Destination $mesaFixture -Recurse -Force
            $fixtureExe = Join-Path $mesaFixture (Split-Path $exePath -Leaf)
            Copy-Item -LiteralPath (Join-Path $mesaBin 'opengl32.dll') -Destination $mesaFixture -Force
            if (Test-Path -LiteralPath (Join-Path $mesaBin 'libgallium_wgl.dll')) {
                Copy-Item -LiteralPath (Join-Path $mesaBin 'libgallium_wgl.dll') -Destination $mesaFixture -Force
            }
            if (-not (Test-Path -LiteralPath $fixtureExe)) { throw "Isolated fixture executable missing" }
            $env:PATH = "$mesaBin;$originalPath"
            $env:GALLIUM_DRIVER = 'llvmpipe'
            $env:LIBGL_ALWAYS_SOFTWARE = '1'
            $exePath = $fixtureExe
            Write-Host 'Workspace GUI smoke: isolated Mesa software renderer selected'
        }
    } catch {
        Write-Host "Workspace GUI smoke: software renderer unavailable: $_"
    }
}
$proc = $null
$started = $false
$gizmoStarted = $false
function Read-WorkspaceLog {
    $log = Get-ChildItem -LiteralPath $data -Recurse -File -ErrorAction SilentlyContinue |
        Where-Object { $_.Name -match '\.log(?:\.|$)' } |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if ($log) {
        try { return [string](Get-Content -LiteralPath $log.FullName -Raw -ErrorAction Stop) } catch { return '' }
    }
    return ''
}
try {
    $proc = Start-Process -FilePath $exePath -WorkingDirectory (Split-Path $exePath) -ArgumentList @('--datadir', ('"' + $data + '"')) -PassThru
    $deadline = (Get-Date).AddMinutes(10)
    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Seconds 2
        $log = Read-WorkspaceLog
        if ($log -match 'Workspace smoke: START') { $started = $true }
        if ($log -match 'Initialize gizmo:') { $gizmoStarted = $true }
        if ($log -match 'Workspace smoke: FAIL') { throw 'Actual GUI workspace button regression failed' }
        if ($log -match 'Workspace smoke: PASS four GUI transitions') {
            if (([regex]::Matches($log,'Workspace switch: complete')).Count -lt 4) {
                throw 'GUI technology changed without completing all four button callbacks'
            }
            if ($log -notmatch 'Workspace smoke: first GUI starts with native SLA preset' -or
                $log -notmatch 'Workspace smoke: two plates=(true|1)') { throw 'Required startup/two-plate fixture was not exercised' }
            if (([regex]::Matches($log,'Workspace frame: presented successfully')).Count -lt 4) {
                throw 'Not all workspace transitions presented a real OpenGL frame'
            }
            if ($log -notmatch 'Workspace smoke: SLA STL imported, objects=[1-9]' -or
                $log -notmatch 'PASS four GUI transitions with two plates and SLA STL import and LCD export' -or
                $log -notmatch 'Workspace smoke: native SLA selected plate origin matched, plate=[0-9]' -or
                $log -notmatch 'Workspace smoke: native island report and layer jump completed, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: red island geometry presented, regions=[1-9]' -or
                $log -notmatch 'Workspace smoke: SLA geometry ZIP completed' -or
                $log -notmatch 'Workspace smoke: island repair action respects disabled supports' -or
                $log -notmatch 'Workspace smoke: positive island repair clicked, confirmed and resliced' -or
                $log -notmatch 'Workspace smoke: actual island multi-contact plan applied, contacts=([2-9]|[1-9][0-9]+)' -or
                $log -notmatch 'Workspace smoke: support repair undo restored original contacts' -or
                $log -notmatch 'Workspace smoke: real SLA brush mouse stroke applied, points=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo restored original brush contact set' -or
                $log -notmatch 'Workspace smoke: real SLA lasso mode=3 added points=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA lasso mode=4 added points=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo restored original lasso contact set, phase=9' -or
                $log -notmatch 'Workspace smoke: one undo restored original lasso contact set, phase=12' -or
                $log -notmatch 'Workspace smoke: real SLA coplanar facet click added points=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo restored original coplanar contact set' -or
                $log -notmatch 'Workspace smoke: real SLA connected mesh plane click added points=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo restored original mesh plane contact set' -or
                $log -notmatch 'Workspace smoke: real SLA support triangle quality dialog reviewed faces=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA dual containment dialog reviewed support vertices=[1-9].*, model vertices=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA member clearance dialog reviewed members=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual SLA member mesh dialog reviewed members=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual SLA auxiliary component review heads=[1-9][0-9]*, bases=[1-9][0-9]*, pairs=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual SLA auxiliary lazy meshes=[1-9][0-9]*, swept pairs=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA recessed surface oriented down, lowest point on bed' -or
                $log -notmatch 'Workspace smoke: one undo restored actual SLA surface orientation' -or
                $log -notmatch 'Workspace smoke: real SLA orientation comparison chart applied chosen physical tilt and placed on bed' -or
                $log -notmatch 'Workspace smoke: real SLA orientation sampled actual closed model sections and charted peak areas' -or
                $log -notmatch 'Workspace smoke: actual selected SLA orientation evaluated nominal physical layers and area profile' -or
                $log -notmatch 'Workspace smoke: actual selected SLA orientation reviewed real model-only contour connectivity' -or
                $log -notmatch 'Workspace smoke: actual full nominal layer risk comparison ranked five physical orientations' -or
                $log -notmatch 'Workspace smoke: one undo restored exact original SLA orientation after advice' -or
                $log -notmatch 'Workspace smoke: actual orientation changed only selected scaled mirrored instance, sibling untouched' -or
                $log -notmatch 'Workspace smoke: one undo restored both exact original SLA instance transforms' -or
                $log -notmatch 'Workspace smoke: real elevated SLA surface measurement distance=3\.[0-9]+' -or
                $log -notmatch 'Workspace smoke: real SLA three-point angle degrees=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA three-point fitted circle radius=[1-9]' -or
                $log -notmatch 'Workspace smoke: SLA three-point angle restarted on fourth click' -or
                $log -notmatch 'Workspace smoke: real SLA facet plane gap mm=[0-9]' -or
                $log -notmatch 'Workspace smoke: SLA facet plane measurement restarted on third click' -or
                $log -notmatch 'Workspace smoke: SLA measurement reset and left model and support geometry unchanged' -or
                $log -notmatch 'Workspace smoke: real precise SLA horizontal cut produced two closed pieces, volume=712' -or
                $log -notmatch 'Workspace smoke: one undo restored original SLA cut model and manual metadata' -or
                $log -notmatch 'Workspace smoke: real SLA vertical plane cut produced two 356 mm3 pieces' -or
                $log -notmatch 'Workspace smoke: one undo restored original SLA vertical cut model' -or
                $log -notmatch 'Workspace smoke: real SLA solid Boolean intersection new plate, volume=360' -or
                $log -notmatch 'Workspace smoke: one undo removed SLA Boolean result plate and preserved inputs' -or
                $log -notmatch 'Workspace smoke: real GOO V3.0 read-only archive layer preview checked, layers=2' -or
                $log -notmatch 'Workspace smoke: real GOO template export matched two original SL1 exposure layers' -or
                $log -notmatch 'Workspace smoke: real GOO original grayscale PNG and full ZIP exported pixel-exact' -or
                $log -notmatch 'Workspace smoke: real unencrypted CTB v2 read-only archive layer preview checked, layers=2' -or
                $log -notmatch 'Workspace smoke: real CTB v2 template export matched two original SL1 exposure layers' -or
                $log -notmatch 'Workspace smoke: real CBDDLP v2 single-level read-only preview checked, layers=2' -or
                $log -notmatch 'Workspace smoke: real CBDDLP v2 template export preserved two bilevel exposure layers' -or
                $log -notmatch 'Workspace smoke: real CBDDLP v2 separate exposure planes and layers previewed, records=4' -or
                $log -notmatch 'Workspace smoke: real selected original exposure PNG and four-plane ZIP exported pixel-exact' -or
                $log -notmatch 'Workspace smoke: actual legacy Photon v1 binary preview preserved original record order and disabled printer export' -or
                $log -notmatch 'Workspace smoke: actual legacy Photon matched template export preserved exact pixels and settings' -or
                $log -notmatch 'Workspace smoke: actual PWS v1 original layer preview and pixel-verified archival exports' -or
                $log -notmatch 'Workspace smoke: actual four-plane PWS original exposures remain separate in preview PNG and ZIP' -or
                $log -notmatch 'Workspace smoke: actual PWS matched template export preserved exact pixels and motion fields' -or
                $log -notmatch 'Workspace smoke: actual PW0 direct grayscale preview and original exports distinguish absent checksum' -or
                $log -notmatch 'Workspace smoke: actual PW0 matched template export preserved 16 grayscale levels and stored checksums' -or
                $log -notmatch 'Workspace smoke: real unencrypted PHZ v2 archive layer preview checked, layers=2' -or
                $log -notmatch 'Workspace smoke: real PHZ v2 template export matched two original SL1 exposure layers' -or
                $log -notmatch 'Workspace smoke: real PHZ original grayscale PNG and full ZIP exported pixel-exact' -or
                $log -notmatch 'Workspace smoke: real legacy ARC SLA job inspection checked layer order and distinct first-layer repeats' -or
                $log -notmatch 'Workspace smoke: real original ARC SLA layer preview drew two record colors and switched layers and groups' -or
                $log -notmatch 'Workspace smoke: real ARC whole-job raw trace chart, longest layer and verified CSV exported' -or
                $log -notmatch 'Workspace smoke: actual ARC comparison preserved sources and identified raw fields and differing layers' -or
                $log -notmatch 'Workspace smoke: actual ARC support-only mixed layers and unverified ending remained read-only' -or
                $log -notmatch 'Workspace smoke: actual ARC selected support group excluded hidden incoming segment and matched raw statistics' -or
                $log -notmatch 'Workspace smoke: actual ARC label totals and raw trace chart preserved mixed support groups' -or
                $log -notmatch 'Workspace smoke: real ARC raw configuration inspection preserved enum and distinct source mismatch' -or
                $log -notmatch 'Workspace smoke: real dedicated laser SLA workspace gated native geometry and routed ARC source evidence' -or
                $log -notmatch 'Workspace smoke: real SLA circular mesh edge radius=[0-9].*, vertices=64' -or
                $log -notmatch 'Workspace smoke: actual circular edge miss cleared result and preserved geometry' -or
                $log -notmatch 'Workspace smoke: actual automatic and clicked miniature model-to-model supports generated native members and both undos restored ordinary support' -or
                $log -notmatch 'Workspace smoke: actual inclined miniature contacts generated native geometry from automatic and clicked candidates and undo preserved ordinary support' -or
                $log -notmatch 'Workspace smoke: actual asymmetric miniature contact dimensions generated native v2 members via automatic and clicked placement and both undos preserved ordinary support' -or
                $log -notmatch 'Workspace smoke: actual saved miniature selection rejected invalid edit preserved other request removed only selected and three undos restored ordinary native support' -or
                $log -notmatch 'Workspace smoke: actual independent native pedestal size applied and restored via real dialog and two undos preserved original ordinary supports' -or
                $log -notmatch 'Workspace smoke: actual verified enlarged native pedestal applied through real size fields and undo restored ordinary support' -or
                $log -notmatch 'Workspace smoke: actual square pedestal shape applied with nominal side and undo restored original native round base' -or
                $log -notmatch 'Workspace smoke: actual independent bottom boss height and diameter produced native profile and undo restored ordinary pedestal' -or
                $log -notmatch 'Workspace smoke: actual independent manually saved native head width rerouted and restored via real dialog and two undos preserved original contact' -or
                $log -notmatch 'Workspace smoke: actual native needle terminal narrowed real head and undo restored round contact' -or
                $log -notmatch 'Workspace smoke: actual native cone cylinder and square terminals selected individually and each undo restored round contact' -or
                $log -notmatch 'Workspace smoke: actual independent upper and lower native connecting diameters applied and undo restored the original taper' -or
                $log -notmatch 'Workspace smoke: actual enlarged upper and lower native connecting diameters passed component clearance and undo restored original taper' -or
                $log -notmatch 'Workspace smoke: actual object default contact head shape regenerated native needle without individual metadata and undo restored round' -or
                $log -notmatch 'Workspace smoke: actual expanded connector colliding with real model was rejected and undo cleared its request' -or
                $log -notmatch 'Workspace smoke: actual connected native pillar diameter reduced through real member editor and undo restored ordinary support' -or
                $log -notmatch 'Workspace smoke: actual selected native square shaft retained physical side and connections and undo restored round pillar' -or
                $log -notmatch 'Workspace smoke: actual independent lower pillar diameter produced tapered native shaft and undo restored constant diameter' -or
                $log -notmatch 'Workspace smoke: actual native tapered and fine needle shaft styles used the physical contact radius and each undo restored nominal shaft' -or
                $log -notmatch 'Workspace smoke: actual direct-head batch shaft style applied through real eligibility preview and undo restored nominal geometry' -or
                $log -notmatch 'Workspace smoke: actual object default native pillar style regenerated without axis metadata and undo restored nominal geometry' -or
                $log -notmatch 'Workspace smoke: actual cross-model miniature candidate review identified two real instances and drew three native members without writing supports' -or
                $log -notmatch 'Workspace smoke: actual exact cross-model candidate replay produced native closed solid volume and enabled STL export without modifying source' -or
                $log -notmatch 'Workspace smoke: actual cross-model support add saved two identities and native exposure geometry, undo restored original plate' -or
                $log -notmatch 'Workspace smoke: actual closed cross-model support rendered 360 filled faces in Prepare view and undo removed the display' -or
                $log -notmatch 'Workspace smoke: real cross-model support used configured nonzero XY correction and preserved connected exposure' -or
                $log -notmatch 'Workspace smoke: actual SLA process support parameter diagram updated rendered profile with native preset and restored original' -or
                $log -notmatch 'Workspace smoke: actual SLA support parameter center previewed three references edited a field applied only native settings and restored opening values' -or
                $log -notmatch 'Workspace smoke: native manual rod surface contact found in actual support mesh pairs' -or
                $log -notmatch 'Workspace smoke: real SLA support quality markers presented, markers=[1-9]' -or
                $log -notmatch 'Workspace smoke: stale SLA support quality markers cleared after drilling' -or
                $log -notmatch 'Workspace smoke: real SLA support member inspected and outlined, lines=37' -or
                $log -notmatch 'Workspace smoke: stale SLA inspected member cleared after drilling' -or
                $log -notmatch 'Workspace smoke: real SLA print report dialog and ZIP completed, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA laser vector geometry preview and CSV matched merged layer' -or
                $log -notmatch 'Workspace smoke: actual variable SLA layer chart and neutral CSV matched geometry, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual variable SLA background calculation cancel and restart verified, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual variable SLA advanced vector ZIP matched all physical layers, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual variable SLA offline process profile missing and explicit rows verified, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual laser variable workspace auto-save and 3MF plate isolation verified, plates=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual variable SLA 3D geometry orbit and path progress verified, paths=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual variable SLA offline timing JSON matched native planning, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: separate SLA laser and LCD workspaces preserve native geometry and isolate file actions' -or
                $log -notmatch 'Workspace smoke: actual six resin ribbon categories and 37 native action glyphs verified' -or
                $log -notmatch 'Workspace smoke: actual fixed category viewport and separate ordered 37 native icon tiles verified' -or
                $log -notmatch 'Workspace smoke: native resin ribbon moved beneath main tabs into center viewport and workspace scroll reset verified' -or
                $log -notmatch 'Workspace smoke: real nine-mode brush parameter diagram changed and cancel preserved settings' -or
                $log -notmatch 'Workspace smoke: actual precise cut angle diagram changed with native fields' -or
                $log -notmatch 'Workspace smoke: actual drain profile diagram changed with native diameter depth and tilt' -or
                $log -notmatch 'Workspace smoke: actual hollow lattice diagram changed when native lattice enabled' -or
                $log -notmatch 'Workspace smoke: actual variable laser chart preview and report pages each visible' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic boolean' -or
                $log -notmatch 'Workspace smoke: actual structured laser process table edited native text and chart reviewed actual rows' -or
                $log -notmatch 'Workspace smoke: actual native resin metric chart preflight' -or
                $log -notmatch 'Workspace smoke: actual resin ribbon collapsed restored and DPI glyph palettes rendered' -or
                $log -notmatch 'Workspace smoke: actual LCD archive pixel statistics page and exposure preview phz' -or
                $log -notmatch 'Workspace smoke: actual LCD archive pixel statistics page and exposure preview ctb' -or
                $log -notmatch 'Workspace smoke: actual LCD archive pixel statistics page and exposure preview goo' -or
                $log -notmatch 'Workspace smoke: actual LCD archive pixel statistics page and exposure preview sl1' -or
                $log -notmatch 'Workspace smoke: actual native resin metric chart mesh repair' -or
                $log -notmatch 'Workspace smoke: actual native resin metric chart support quality' -or
                $log -notmatch 'Workspace smoke: actual native resin metric chart contact class counts' -or
                $log -notmatch 'Workspace smoke: actual native resin metric chart support solid counts' -or
                $log -notmatch 'Workspace smoke: actual native resin metric chart manual brace requested geometry' -or
                $log -notmatch 'Workspace smoke: actual native resin metric chart print report area' -or
                $log -notmatch 'Workspace smoke: actual offline timing pages and known phase chart matched native report' -or
                $log -notmatch 'Workspace smoke: actual laser machine reference coverage chart rendered from imported native fields' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic slicing mode' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic support regions' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic contact editor' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic object branching' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic miniature support' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic cross model miniature' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic base size' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic contact head width' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic drain plugs' -or
                $log -notmatch 'Workspace smoke: actual native tool parameter schematic island contact plan' -or
                $log -notmatch 'Workspace smoke: real native resin visual parameter center rendered all 18 preset groups' -or
                $log -notmatch 'Workspace smoke: actual isolated laser machine profile 71 known keys import edit restore persisted' -or
                $log -notmatch 'Workspace smoke: actual physical layer override repeat metadata and CSV verified, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual short and regular segment reference classification and CSV verified, paths=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual neutral non-printing travel visibility and timing JSON verified, gaps=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual auxiliary mechanism schedule and replacement-phase JSON verified, events=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual neutral work statistics charts and exact CSV verified, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual original-slicer handoff aligned STL neutral plan and source evidence verified, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual native ARC offline scan draft re-read exact layer visits and reference tokens, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual complete ARC template candidate preserved literal framing and matched native scan groups, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual ARC reference recipe generated distinct native fixed layer count from verified source framing' -or
                $log -notmatch 'Workspace smoke: real SLA laser vector stack ZIP matched all native layers, alternating=90' -or
                $log -notmatch 'Workspace smoke: actual concentric neutral geometry preview and CSV ZIP matched native merged layers' -or
                $log -notmatch 'Workspace smoke: zero and multiple neutral contour passes actual preview CSV and stack matched merged layers' -or
                $log -notmatch 'Workspace smoke: actual cross-grid dual-color preview CSV ZIP and 0.005 mm fine linear geometry matched merged layers' -or
                $log -notmatch 'Workspace smoke: actual geometric 50 percent fill density effective spacing preview CSV and ZIP matched merged layers' -or
                $log -notmatch 'Workspace smoke: actual short fill length classification orange preview CSV and ZIP matched merged layers without changing geometry' -or
                $log -notmatch 'Workspace smoke: actual first layer geometric repeat workload and ordinary layer unchanged CSV ZIP matched merged layers' -or
                $log -notmatch 'Workspace smoke: actual per-object SLA slicing mode applied to regenerated geometry and undo restored inheritance' -or
                $log -notmatch 'Workspace smoke: actual SLA enforcer region and enforced-only mode regenerated manual contacts unchanged and undo restored original' -or
                $log -notmatch 'Workspace smoke: actual SLA object branching profile regenerated requested physical base and undo restored inherited standard' -or
                $log -notmatch 'Workspace smoke: real SLA wall thickness dialog recalculated samples=[1-9].*, measured=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA wall risk points presented, markers=[1-9]' -or
                $log -notmatch 'Workspace smoke: stale SLA wall risk points cleared after drilling' -or
                $log -notmatch 'Workspace smoke: real SLA cavity dialog reviewed layers=[1-9].*, enclosed=[0-9]' -or
                $log -notmatch 'Workspace smoke: real tilted SLA drain hole placed, angle=30' -or
                $log -notmatch 'Workspace smoke: tilted SLA drain model resliced with extended cutter' -or
                $log -notmatch 'Workspace smoke: real combined SLA drain edit dialog exercised' -or
                $log -notmatch 'Workspace smoke: real selected SLA drain hole reoriented, angle=0' -or
                $log -notmatch 'Workspace smoke: reoriented SLA drain hole resliced with normal cutter' -or
                $log -notmatch 'Workspace smoke: one undo restored pre-reorientation drain direction' -or
                $log -notmatch 'Workspace smoke: one undo restored original drain holes' -or
                $log -notmatch 'Workspace smoke: real automatic SLA through hole placed, depth=[1-9]' -or
                $log -notmatch 'Workspace smoke: automatic SLA through hole resliced to far cap' -or
                $log -notmatch 'Workspace smoke: real SLA drain plug separate plate created, plugs=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo removed SLA drain plug plate and preserved original hole' -or
                $log -notmatch 'Workspace smoke: one undo restored original automatic drain holes' -or
                $log -notmatch 'Workspace smoke: actual configured six-sided rotated drain placed resliced native closed polygon cutter and undo restored original' -or
                $log -notmatch 'Workspace smoke: real configured world minus Z drain preserved independent X Y physical axis resliced and undo restored original' -or
                $log -notmatch 'Workspace smoke: actual SLA mesh inspection cleaned duplicate filled planar opening resliced closed solid and undo restored source' -or
                $log -notmatch 'Workspace smoke: actual pre-slice current plate report verified registered source topology without modifying geometry' -or
                $log -notmatch 'Workspace smoke: real enclosed SLA cavity outlines presented, sections=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual selected enclosed cavity layer section and chart verified then restored original outlines' -or
                $log -notmatch 'Workspace smoke: actual selected cavity planar material crossing reported verified external boundary' -or
                $log -notmatch 'Workspace smoke: actual selected cavity wall centerline verified original 3D entry and shell exit' -or
                $log -notmatch 'Workspace smoke: actual requested drain diameter ray bundle verified common inner depth' -or
                $log -notmatch 'Workspace smoke: actual selected bore same-object support and pad envelope statuses verified' -or
                $log -notmatch 'Workspace smoke: actual selected bore shell solid volumes and both cap slabs verified' -or
                $log -notmatch 'Workspace smoke: actual selected bore same-plate other-instance envelope report verified' -or
                $log -notmatch 'Workspace smoke: actual native shared model instance joint bore review verified' -or
                $log -notmatch 'Workspace smoke: actual candidate bore wireframe rendered 97 lines and cleared edited or restored geometry' -or
                $log -notmatch 'Workspace smoke: actual candidate drain canceled then confirmed native extended cutter resliced and undo restored closed cavity' -or
                $log -notmatch 'Workspace smoke: actual candidate explicit shared-copy count confirmed in native dialog' -or
                $log -notmatch 'Workspace smoke: real two-copy joint drain blocked without review confirmed once resliced both copies and undo restored cavity' -or
                $log -notmatch 'Workspace smoke: actual placed candidate before after cavity counts and bore residual review verified' -or
                $log -notmatch 'Workspace smoke: actual confirmed candidate saved native 3MF reopened with identical physical drain metadata' -or
                $log -notmatch 'Workspace smoke: stale SLA cavity outlines cleared after geometry reslice' -or
                $log -notmatch 'Workspace smoke: real enclosed SLA cavity volume presented, components=[1-9].*, triangles=[1-9]' -or
                $log -notmatch 'Workspace smoke: stale SLA cavity volumes cleared after geometry reslice' -or
                $log -notmatch 'Workspace smoke: real SLA open cup suction screening, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA open cup restricted vent area analysis, sections=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA restricted vent chart and peak layer matched native area, stale chart cleared' -or
                $log -notmatch 'Workspace smoke: real SLA cyan restricted vent 3D overlay rendered at native peak, threshold change cleared only vent' -or
                $log -notmatch 'Workspace smoke: SLA temporary pocket risk cleared on real solid reslice' -or
                $log -notmatch 'Workspace smoke: real SLA peak suction pocket outlines rendered, sections=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA suction risk layer navigation rendered alternate layer=[1-9]' -or
                $log -notmatch 'Workspace smoke: SLA peak suction pocket outlines invalidated on real solid reslice' -or
                $log -notmatch 'Workspace smoke: real SLA tapered drain hole placed, entry=4, end=2' -or
                $log -notmatch 'Workspace smoke: native SLA tapered cutter and entry slices verified, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: real SLA matching tapered plug plate created, base=[1-9].*, tip=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo removed matching SLA taper plug plate and preserved tapered hole' -or
                $log -notmatch 'Workspace smoke: restored original SLA taper baseline sliced after undo' -or
                $log -notmatch 'Workspace smoke: real SLA hole profile replaced, entry=5, end=1.5, depth=5' -or
                $log -notmatch 'Workspace smoke: native SLA edited hole profile resliced, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: real tilted SLA taper edit and native frustum sections verified, layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo restored normal native SLA taper after tilted edit' -or
                $log -notmatch 'Workspace smoke: one undo restored original SLA hole profile' -or
                $log -notmatch 'Workspace smoke: one undo restored original tapered drain holes' -or
                $log -notmatch 'Workspace smoke: real SLA automatic tapered drain placement, depth=[1-9]' -or
                $log -notmatch 'Workspace smoke: automatic tilted SLA taper verified entry and far exit layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual tilted drain bore core reviewed native model and support slices' -or
                $log -notmatch 'Workspace smoke: selected actual bore sections show native record range and separate residual peaks' -or
                $log -notmatch 'Workspace smoke: selected actual bore record displays native core and clipped section outlines' -or
                $log -notmatch 'Workspace smoke: actual tilted bore native sampled free-region passage checked' -or
                $log -notmatch 'Workspace smoke: one undo restored original automatic tapered hole state' -or
                $log -notmatch 'Workspace smoke: real SLA crossbrace diameter regenerated, widened=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo restored nominal SLA crossbrace tree' -or
                $log -notmatch 'Workspace smoke: real SLA individual crossbrace override regenerated, widened=1' -or
                $log -notmatch 'Workspace smoke: one undo restored individual SLA brace diameter and metadata' -or
                $log -notmatch 'Workspace smoke: real SLA redundant automatic crossbrace removed, count=1' -or
                $log -notmatch 'Workspace smoke: one undo restored removed SLA crossbrace and native geometry' -or
                $log -notmatch 'Workspace smoke: real SLA manual pillar connection regenerated, links=1' -or
                $log -notmatch 'Workspace smoke: actual SLA stored pillar link edited and physically regenerated' -or
                $log -notmatch 'Workspace smoke: one undo restored edited SLA manual pillar link endpoints and diameter' -or
                $log -notmatch 'Workspace smoke: one undo removed manual SLA pillar connection' -or
                $log -notmatch 'Workspace smoke: real SLA individual pillar diameter regenerated, widened=1' -or
                $log -notmatch 'Workspace smoke: one undo restored original SLA pillar diameter' -or
                $log -notmatch 'Workspace smoke: real SLA manual pillar link series regenerated, links=2' -or
                $log -notmatch 'Workspace smoke: one undo removed complete SLA manual link series' -or
                $log -notmatch 'Workspace smoke: real pillar to automatic crossbrace branch regenerated' -or
                $log -notmatch 'Workspace smoke: one undo restored actual manual support branch' -or
                $log -notmatch 'Workspace smoke: real connection between two original automatic crossbraces regenerated' -or
                $log -notmatch 'Workspace smoke: real support member closed-mesh exact overlap inspected, valid=[01]' -or
                $log -notmatch 'Workspace smoke: real native auxiliary component exact overlap inspected, valid=[01]' -or
                $log -notmatch 'Workspace smoke: one undo restored dual crossbrace connection' -or
                $log -notmatch 'Workspace smoke: real split support path regenerated two native rods with a shared joint' -or
                $log -notmatch 'Workspace smoke: actual v5 dependent branch attached to native root manual rod, manual rods=3' -or
                $log -notmatch 'Workspace smoke: actual dependent relocation rebuilt only the verified child axis' -or
                $log -notmatch 'Workspace smoke: one undo restored exact original dependent rod request' -or
                $log -notmatch 'Workspace smoke: actual v6 chained branch generated fourth manual rod on existing child' -or
                $log -notmatch 'Workspace smoke: actual connected subtree relocation remapped child and descendant, four rods retained' -or
                $log -notmatch 'Workspace smoke: actual subtree proportional diameters rebuilt and preserved unrelated root' -or
                $log -notmatch 'Workspace smoke: actual complete subtree preview drew original and proposed descendant axes' -or
                $log -notmatch 'Workspace smoke: actual subtree changed external anchor and retained parent and descendants' -or
                $log -notmatch 'Workspace smoke: one undo restored original external subtree anchor' -or
                $log -notmatch 'Workspace smoke: actual subtree changed verified manual parent without cycle and retained four rods' -or
                $log -notmatch 'Workspace smoke: one undo restored prior actual manual parent and external anchor' -or
                $log -notmatch 'Workspace smoke: one undo restored original multi-level subtree geometry request' -or
                $log -notmatch 'Workspace smoke: actual v6 intermediate subtree removed child and descendant but preserved root' -or
                $log -notmatch 'Workspace smoke: actual dependency tree showed native parent axes and selected real subtree action' -or
                $log -notmatch 'Workspace smoke: one undo restored complete v6 dependency subtree' -or
                $log -notmatch 'Workspace smoke: one undo restored v5 after native chained branch' -or
                $log -notmatch 'Workspace smoke: dependent branch undo restored root split metadata' -or
                $log -notmatch 'Workspace smoke: actual root cascade removed parent and child in one native rebuild' -or
                $log -notmatch 'Workspace smoke: one undo restored v5 root and dependent branch metadata' -or
                $log -notmatch 'Workspace smoke: actual support joint preview drew native legs, rejected invalid input and restored valid route' -or
                $log -notmatch 'Workspace smoke: actual redundant model collision repair plan reviewed, recommended=[0-9]' -or
                $log -notmatch 'Workspace smoke: real split joint merged back to a single native rod' -or
                $log -notmatch 'Workspace smoke: two distinct undos restored split then original support geometry' -or
                $log -notmatch 'Workspace smoke: real SLA precise translation moved two surface contacts' -or
                $log -notmatch 'Workspace smoke: one undo restored precise SLA contact translation' -or
                $log -notmatch 'Workspace smoke: actual SLA contact categories selected native flags and toggled real contact markers without edits' -or
                $log -notmatch 'Workspace smoke: actual native support solid category visibility partitioned real faces and restored original display without edits' -or
                $log -notmatch 'Workspace smoke: real SLA contact rotation and scale regenerated two surface contacts' -or
                $log -notmatch 'Workspace smoke: one undo restored SLA contact rotation and scale' -or
                $log -notmatch 'Workspace smoke: real weak contact repair added verified surface contacts, contacts=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo restored SLA weak contact repair' -or
                $log -notmatch 'Workspace smoke: actual SLA main cavity dialog retained one of two closed cavities' -or
                $log -notmatch 'Workspace smoke: actual hollow section modeless height sweep and full view restore preserved native geometry' -or
                $log -notmatch 'Workspace smoke: one undo restored two native SLA hollow cavities and layer sections' -or
                $log -notmatch 'Workspace smoke: real SLA open lattice GUI added native internal material and layer sections' -or
                $log -notmatch 'Workspace smoke: one undo restored actual SLA cavity mesh and material layers after lattice' -or
                $log -notmatch 'Workspace smoke: real SLA curved mesh patch click crossed ridge, points=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo restored original curved patch contact set' -or
                $log -notmatch 'Workspace smoke: real SLA smooth wrap selected full connected roof without crossing sharp walls, points=[1-9]' -or
                $log -notmatch 'Workspace smoke: one undo restored original smooth wrap contact set' -or
                $log -notmatch 'Workspace smoke: real SLA plate geometry review presented model, support and pad, excluded own contacts' -or
                $log -notmatch 'Workspace smoke: actual native layer overlap dialog excluded same-instance model and supports' -or
                $log -notmatch 'Workspace smoke: real same-instance model support overlap review, pairs=[0-9]' -or
                $log -notmatch 'Workspace smoke: actual support-only first plate layer reachability reviewed native sections' -or
                $log -notmatch 'Workspace smoke: actual green reachable support layer geometry rendered and hidden' -or
                $log -notmatch 'Workspace smoke: actual whole-print inherited unlinked layer reachability reviewed' -or
                $log -notmatch 'Workspace smoke: actual inherited unlinked blue geometry rendered and hidden' -or
                $log -notmatch 'Workspace smoke: actual inherited risk traced to verified earlier source exposure region' -or
                $log -notmatch 'Workspace smoke: actual risk origin opens scoped repair confirmation and honors disabled supports' -or
                $log -notmatch 'Workspace smoke: actual isolated source layer support plan scoped contacts and cancelled without mutation' -or
                $log -notmatch 'Workspace smoke: actual batch source layer plan matches verified contact count' -or
                $log -notmatch 'Workspace smoke: actual confirmed repair before and after native slice comparison verified' -or
                $log -notmatch 'Workspace smoke: real two-pillar native model support overlap checked independently, pairs=[0-9]' -or
                $log -notmatch 'Workspace smoke: actual selected model pad exact Boolean overlap inspected, valid=([01]|true|false)' -or
                $log -notmatch 'Workspace smoke: actual full plate exact overlap review excluded same-instance components, pairs=0' -or
                $log -notmatch 'Workspace smoke: actual optional closed shell overlap analysis checked, attempted=([01]|true|false), valid=([01]|true|false)' -or
                $log -notmatch 'Workspace smoke: actual weak layer contacts classified real merged regions, weak=[1-9]' -or
                $log -notmatch 'Workspace smoke: real orange weak contact overlay rendered and navigated, hidden on request' -or
                $log -notmatch 'Workspace smoke: actual SLA export button wrote SL1, matched preview layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual read-only SL1 inspection dialog matched layers=[1-9]' -or
                $log -notmatch 'Workspace smoke: original SL1 layer preview and byte-identical PNG save verified, layer=2' -or
                $log -notmatch 'Workspace smoke: original SL1 full archive GUI copy verified byte-identical, bytes=[1-9]' -or
                $log -notmatch 'Workspace smoke: actual sliced SLA project backup completed' -or
                $log -notmatch 'Workspace smoke: LCD exposure ZIP completed, layers=[1-9]') {
                # Keep all mandatory conditions above. Report the exact missing
                # marker(s) to make a failed GUI gate diagnosable.
                $scriptSource = Get-Content -LiteralPath $PSCommandPath -Raw
                $requirements = [regex]::Matches($scriptSource, '\$log -notmatch ''([^'']*Workspace smoke:[^'']*)''')
                foreach ($requirement in $requirements) {
                    $required = $requirement.Groups[1].Value
                    if ($log -notmatch $required) { Write-Host "Missing mandatory GUI marker: $required" }
                }
                throw 'Actual SLA import, slicing, preview and LCD export regression was not completed'
            }
            if ($proc.HasExited) { throw "GUI exited after workspace switch: $($proc.ExitCode)" }
            if ($log -notmatch 'Workspace smoke: actual Simplified Chinese runtime catalog activated' -or
                $log -notmatch 'Workspace smoke: actual Chinese six categories and 37 action captions and tooltips verified' -or
                $log -notmatch 'Workspace smoke: actual Chinese atlas labels and enum/boolean values verified, rows=[1-9][0-9]+' -or
                $log -notmatch 'Workspace smoke: actual Chinese material and archive choices preserve serialized tokens' -or
                $log -notmatch 'Workspace smoke: actual blueprint draft changes preview only, invalid input rejected and reset restored native values' -or
                $log -notmatch 'Workspace smoke: actual blueprint parameter apply and restore updated native material preset' -or
                $log -notmatch 'Workspace smoke: actual dark brush parameter pair visible and gold value selects field' -or
                $log -notmatch 'Workspace smoke: actual dark drain parameter pair visible' -or
                $log -notmatch 'Workspace smoke: actual dark lattice parameter pair visible') {
                throw 'Required actual Simplified Chinese UI checks did not complete'
            }
            Write-Host 'Workspace GUI smoke: PASS (four original button callbacks, with event-loop intervals; Simplified Chinese UI)'
            exit 0
        }
        if ($proc.HasExited) {
            if ($proc.ExitCode -ne 0 -or $started -or $gizmoStarted -or $log -match 'ACCESS_VIOLATION|Exception Code') {
                throw "GUI crashed during startup, workspace switch or model import: $($proc.ExitCode)"
            }
            throw "Actual Simplified Chinese GUI did not reach its initialized state; exit $($proc.ExitCode)"
        }
    }
    if ($started -or $gizmoStarted) { throw 'Actual GUI workspace switch or gizmo initialization timed out after starting' }
    throw 'Actual Simplified Chinese GUI did not start before the deadline'
} finally {
    $diagnostic = Read-WorkspaceLog
    if ($diagnostic) {
        Write-Host '--- GUI stage markers ---'
        ($diagnostic -split "\r?\n" | Where-Object { $_ -match 'Workspace smoke:|SLA exposure bounds:|SLA selected plate|SLA platform|SLA model or supports extend outside|All generated LCD exposure layers are black|SlicingError' } | Select-Object -Last 40) | ForEach-Object { Write-Host $_ }
        Write-Host '--- GUI log tail ---'
        ($diagnostic -split "\r?\n" | Select-Object -Last 100) | ForEach-Object { Write-Host $_ }
    }
    if ($proc -and -not $proc.HasExited) { Stop-Process -Id $proc.Id -Force }
    Remove-Item Env:ENTROPY_WORKSPACE_GUI_SMOKE -ErrorAction SilentlyContinue
    Remove-Item Env:ENTROPY_WORKSPACE_SMOKE_MODEL -ErrorAction SilentlyContinue
    Remove-Item Env:GALLIUM_DRIVER -ErrorAction SilentlyContinue
    Remove-Item Env:LIBGL_ALWAYS_SOFTWARE -ErrorAction SilentlyContinue
    $env:PATH = $originalPath
    if (Test-Path -LiteralPath $mesaFixture) { Remove-Item -LiteralPath $mesaFixture -Recurse -Force -ErrorAction SilentlyContinue }
}
