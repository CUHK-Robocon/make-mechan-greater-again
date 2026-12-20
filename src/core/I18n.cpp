#include "core/I18n.hpp"

#include <atomic>
#include <cstring>
#include <string_view>
#include <unordered_map>

namespace bto::i18n {

namespace {

std::atomic<int> g_lang{static_cast<int>(UiLanguage::En)};

struct TranslationRow {
    const char* en;
    const char* zhCN;
    const char* zhTW;
    const char* jaJP;
};

constexpr TranslationRow kTranslations[] = {
    // --- Ribbon & Quick Access ---
    {"Import", "导入", "匯入", "読込"},
    {"CAD", "CAD", "CAD", "CAD"},
    {"Import CAD", "导入 CAD", "匯入 CAD", "CAD 読込"},
    {"Import CAD Files", "导入 CAD 文件", "匯入 CAD 檔案", "CAD ファイル読込"},
    {"Import CAD File(s)", "导入 CAD 文件", "匯入 CAD 檔案", "CAD ファイル読込"},
    {"Parts", "零件", "零件", "部品"},
    {"Bodies", "实体", "實體", "ボディ"},
    {"Parts & Bodies", "零件与实体", "零件與實體", "部品・ボディ"},
    {"Parts & Function", "零件与功能", "零件與功能", "部品と機能"},
    {"Parts Overview", "零件总览", "零件總覽", "部品一覧"},
    {"Board", "板件", "板件", "板材"},
    {"TopOpt", "拓扑优化", "拓撲優化", "トポ最適化"},
    {"Board Topology Optimization", "板件拓扑优化", "板件拓撲優化", "板材トポロジー最適化"},
    {"Auto-", "自动", "自動", "自動"},
    {"Fabricate", "制造导出", "製造匯出", "製造出力"},
    {"Auto-Fabricate", "自动制造导出", "自動製造匯出", "自動製造出力"},
    {"Auto-Fabricate Converter", "自动制造格式转换", "自動製造格式轉換", "自動製造フォーマット変換"},
    {"Export", "导出", "匯出", "出力"},
    {"Output", "输出", "輸出", "ファイル"},
    {"Export Output Files", "导出输出文件", "匯出輸出檔案", "出力ファイル書き出し"},
    {"Load Temp Session", "加载临时会话", "載入暫存工作階段", "一時セッション読込"},
    {"Open Temp Folder", "打开临时文件夹", "開啟暫存資料夾", "一時フォルダを開く"},
    {"Save Changes", "保存更改", "儲存變更", "変更を保存"},
    {"No active part", "未打开文件", "未開啟檔案", "ファイル未選択"},

    // --- Categories ---
    {"Tube", "管材", "管材", "パイプ"},
    {"Shaft", "轴件", "軸件", "シャフト"},
    {"Other", "其他", "其他", "その他"},
    {"Edges", "边线", "邊線", "エッジ"},
    {"Show All", "全部显示", "全部顯示", "すべて表示"},
    {"Show All 3D", "显示全部 3D", "顯示全部 3D", "3D 全表示"},
    {"All Parts", "全部文件", "全部檔案", "全ファイル"},
    {"Switch Part", "切换文件", "切換檔案", "ファイル切替"},

    // --- Viewport ---
    {"Zoom to Fit", "缩放至全图", "縮放至全圖", "全体表示"},
    {"Isometric View", "等轴测视图", "等角視圖", "アイソメトリック"},
    {"Front View", "前视图", "前視圖", "正面図"},
    {"Top View", "俯视图", "上視圖", "平面図"},
    {"Right View", "右视图", "右視圖", "右側面図"},
    {"Show CAD B-Rep Edges", "显示 CAD 边线", "顯示 CAD 邊線", "CAD エッジ表示"},
    {"3D Assembly", "3D 装配体", "3D 組裝體", "3D アセンブリ"},
    {"3D Preview", "3D 预览", "3D 預覽", "3D プレビュー"},

    // --- Import CAD Workspace ---
    {"+  Import .SLDPRT / .SLDASM / .STEP...", "+  导入 .SLDPRT / .SLDASM / .STEP...", "+  匯入 .SLDPRT / .SLDASM / .STEP...", "+  .SLDPRT / .SLDASM / .STEP を読込..."},
    {"Load Session...", "加载会话...", "載入工作階段...", "セッション読込..."},
    {"Clear All", "清空", "清空", "すべてクリア"},
    {"Files", "文件", "檔案", "ファイル"},
    {"bodies", "个实体", "個實體", "ボディ"},
    {"body", "个实体", "個實體", "ボディ"},
    {"No CAD files imported yet", "尚未导入 CAD 文件", "尚未匯入 CAD 檔案", "CAD ファイルが未読込です"},
    {"Click Import above to add parts or assemblies.\nNew files are appended automatically.",
     "点击上方导入按钮添加零件或装配体。\n新文件会自动追加到当前列表。",
     "點擊上方匯入按鈕新增零件或組裝體。\n新檔案會自動附加至目前清單。",
     "上の読込ボタンから部品・アセンブリを追加します。\n新しいファイルは自動で追加されます。"},
    {"Add more files with + Import above (existing files are kept).",
     "点击上方 + 导入 可继续添加文件（保留已有文件）。",
     "點擊上方 + 匯入 可繼續新增檔案（保留既有檔案）。",
     "上の + 読込 から追加できます（既存ファイルは保持）。"},
    {"Reload from Disk", "从磁盘重新加载", "從磁碟重新載入", "ディスクから再読込"},
    {"Re-read this file from disk (bypassing cache) and replace its bodies.",
     "忽略缓存重新读取此文件，并替换其现有实体。",
     "忽略快取重新讀取此檔案，並取代其現有實體。",
     "キャッシュを使わず再読込し、ボディを置き換えます。"},
    {"Remove File", "移除文件", "移除檔案", "ファイルを削除"},
    {"Remove this file and its bodies from the current session.",
     "从当前会话移除此文件及其所有实体。",
     "從目前工作階段移除此檔案及其所有實體。",
     "現在のセッションからこのファイルとボディを削除します。"},
    {"Parts ->", "零件 ->", "零件 ->", "部品 ->"},
    {"Board TopOpt ->", "板件优化 ->", "板件優化 ->", "板材最適化 ->"},
    {"Fabricate ->", "制造导出 ->", "製造匯出 ->", "製造出力 ->"},
    {"Auto-Fabricate ->", "自动制造 ->", "自動製造 ->", "自動製造 ->"},

    // --- Parts Workspace & Context Menu ---
    {"Right-click or press H / Tab to hide a body",
     "右键或按 H / Tab 隐藏实体",
     "右鍵或按 H / Tab 隱藏實體",
     "右クリックまたは H / Tab でボディを非表示"},
    {"File:", "文件:", "檔案:", "ファイル:"},
    {"Vis", "显示", "顯示", "表示"},
    {"Body", "实体", "實體", "ボディ"},
    {"Category", "类别", "類別", "分類"},
    {"Opt", "优化", "優化", "最適"},
    {"Hide Body", "隐藏实体", "隱藏實體", "ボディを非表示"},
    {"Show Body", "显示实体", "顯示實體", "ボディを表示"},
    {"Isolate Body (Hide Others)", "孤立实体（隐藏其他）", "孤立實體（隱藏其他）", "単独表示（他を非表示）"},
    {"Export Tube PDF...", "导出管材 PDF...", "匯出管材 PDF...", "パイプ PDF 出力..."},
    {"Set Category", "设置类别", "設定類別", "分類を変更"},
    {"Click any body in 3D or the list.", "点击 3D 视图或列表中的任意实体。", "點擊 3D 視圖或清單中的任意實體。", "3D または一覧のボディをクリックしてください。"},
    {"Export PDF...", "导出 PDF...", "匯出 PDF...", "PDF 出力..."},
    {"Export Tube Drawing PDF", "导出管材工程图 PDF", "匯出管材工程圖 PDF", "パイプ図面 PDF を出力"},
    {"Generate an A4 engineering drawing PDF for this tube.",
     "为此管材生成 A4 工程图 PDF。",
     "為此管材產生 A4 工程圖 PDF。",
     "このパイプの A4 図面 PDF を生成します。"},

    // --- Auto-Fabricate Workspace ---
    {"Reset", "重置", "重設", "リセット"},
    {"Inc", "包含", "包含", "対象"},
    {"Type", "类型", "類型", "種別"},
    {"Skipped", "跳过", "略過", "スキップ"},
    {"Skip", "跳过", "略過", "スキップ"},
    {"Tube (PDF)", "管材 (PDF)", "管材 (PDF)", "パイプ (PDF)"},
    {"Export MechKit_Export/", "导出 MechKit_Export/", "匯出 MechKit_Export/", "MechKit_Export/ に出力"},
    {"Tube PDF...", "管材 PDF...", "管材 PDF...", "パイプ PDF..."},
    {"STL Settings...", "STL 设置...", "STL 設定...", "STL 設定..."},
    {"Open Folder", "打开文件夹", "開啟資料夾", "フォルダを開く"},
    {"Export Selected Tube PDF", "导出所选管材 PDF", "匯出所選管材 PDF", "選択パイプ PDF 出力"},
    {"Export a standalone A4 engineering drawing PDF (with X<#>_<part> box) for the selected Tube.",
     "为所选管材导出独立的 A4 工程图 PDF（右下角含 X<#>_<零件名> 标注框）。",
     "為所選管材匯出獨立的 A4 工程圖 PDF（右下角含 X<#>_<零件名> 標註框）。",
     "選択したパイプの A4 図面 PDF（右下に X<#>_<部品名> 枠付き）を出力します。"},

    // --- Display / Language / Modals ---
    {"Language", "语言", "語言", "言語"},
    {"Display: Font & Relative UI Size", "显示：字体与界面缩放", "顯示：字型與介面縮放", "表示：フォントと UI サイズ"},
    {"Font", "字体", "字型", "フォント"},
    {"Font Size", "字号", "字型大小", "文字サイズ"},
    {"UI Scale", "界面缩放", "介面縮放", "UI スケール"},
    {"Reset Default", "恢复默认", "重設預設", "初期値に戻す"},
    {"STL Export Settings...", "STL 导出设置...", "STL 匯出設定...", "STL 出力設定..."},
    {"Output Format & Units", "输出格式与单位", "輸出格式與單位", "出力形式と単位"},
    {"Resolution (Facet Deviation & Angle)", "网格精度（弦偏差与角度）", "網格精度（弦偏差與角度）", "解像度（偏差・角度）"},
    {"Coarse", "粗糙", "粗糙", "粗い"},
    {"Fine", "精细", "精細", "細かい"},
    {"Custom", "自定义", "自訂", "カスタム"},
    {"Binary (Compact, Recommended)", "二进制（体积小，推荐）", "二進位（檔案小，建議）", "バイナリ（推奨）"},
    {"ASCII (Plain Text)", "ASCII（纯文本）", "ASCII（純文字）", "ASCII（テキスト）"},
    {"Reset STL Defaults", "重置 STL 默认值", "重設 STL 預設值", "STL 設定を初期化"},
    {"Done", "完成", "完成", "完了"},
    {"Close", "关闭", "關閉", "閉じる"},
    {"Cancel", "取消", "取消", "キャンセル"},
    {"Overwrite", "覆盖", "覆蓋", "上書き"},
    {"Skip Duplicates", "跳过重复项", "略過重複項", "重複をスキップ"},
    {"Update Existing", "更新现有文件", "更新現有檔案", "既存を更新"},
    {"Skip Existing", "跳过现有文件", "略過現有檔案", "既存をスキップ"},
    {"Check for Update", "检查更新", "檢查更新", "更新を確認"},
    {"Browse...", "浏览...", "瀏覽...", "参照..."},
    {"Optimized .SLDPRT", "优化后 .SLDPRT", "優化後 .SLDPRT", "最適化 .SLDPRT"},
    {"Export .SLDPRT", "导出 .SLDPRT", "匯出 .SLDPRT", ".SLDPRT を出力"},
    {"SW Version", "SW 版本", "SW 版本", "SW バージョン"},
    {"Report", "报告", "報告", "レポート"},
    {"The following file(s) are already imported:",
     "以下文件已导入：",
     "以下檔案已匯入：",
     "以下のファイルは既に読み込まれています："},
    {"Overwrite reloads the listed file(s) from disk and replaces their bodies.\nOther imported files remain unchanged.",
     "选择“覆盖”将从磁盘重新读取上述文件并替换其实体。\n其他已导入文件保持不变。",
     "選擇「覆蓋」將從磁碟重新讀取上述檔案並取代其實體。\n其他已匯入檔案維持不變。",
     "「上書き」は上記ファイルをディスクから再読込して置換します。\n他の読込済みファイルは維持されます。"},
    {"Existing optimized .SLDPRT file(s) found in:",
     "以下目录中已存在优化后的 .SLDPRT 文件：",
     "以下目錄中已存在優化後的 .SLDPRT 檔案：",
     "次のフォルダに最適化済み .SLDPRT があります："},
    {"Fabrication files already exist for part(s) in:",
     "以下目录中已存在制造导出文件：",
     "以下目錄中已存在製造匯出檔案：",
     "次のフォルダに製造出力ファイルが既に存在します："},
    {"Processing CAD Data...", "正在处理 CAD 数据...", "正在處理 CAD 資料...", "CAD データを処理中..."},

    // --- Board TopOpt Key Controls ---
    {"Optimization Progress", "优化进度", "優化進度", "最適化の進捗"},
    {"Next ->", "下一个 ->", "下一個 ->", "次へ ->"},
    {"Run Optimization", "运行优化", "執行優化", "最適化を実行"},
    {"Re-Run Optimization", "重新优化", "重新優化", "再最適化を実行"},
    {"Status: OPTIMIZING...", "状态：优化中...", "狀態：優化中...", "状態：最適化中..."},
    {"PENDING", "待优化", "待優化", "未実行"},
    {"Apply CNC Defaults", "应用 CNC 默认值", "套用 CNC 預設值", "CNC 初期値を適用"},
    {"Double-Sided (Anti-Warp)", "双面掏槽（防翘曲）", "雙面掏槽（防翹曲）", "両面ポケット（反り防止）"},
    {"Single-Sided (Flat Back)", "单面掏槽（背面平整）", "單面掏槽（背面平整）", "片面ポケット（裏面フラット）"},
    {"Select All", "全选", "全選", "すべて選択"},
    {"Combine Adjacent", "合并相邻孔腔", "合併相鄰孔腔", "隣接ポケット結合"},
    {"Restore All", "全部恢复", "全部復原", "すべて復元"},
    {"Cancel All", "全部取消", "全部取消", "すべて解除"},
    {"Defaults", "默认值", "預設值", "既定値"},
    {"< Prev", "< 上一个", "< 上一個", "< 前へ"},
    {"Next >", "下一个 >", "下一個 >", "次へ >"},
    {"Fix All", "全部固定", "全部固定", "すべて固定"},
    {"Load All", "全部加载", "全部載入", "すべて荷重"},
    {"Tag Holes on Canvas", "在画布标记孔位", "在畫布標記孔位", "キャンバスで穴を指定"},
    {"Re-Detect Roles", "重新识别角色", "重新識別角色", "役割を再検出"},
    {"Got It — Start Optimizing", "知道了 — 开始优化", "知道了 — 開始優化", "了解 — 最適化を開始"},

    // --- Parameter Default Menu (UiIcons) ---
    {"Save as User Default", "保存为用户默认值", "儲存為使用者預設值", "ユーザー既定値に保存"},
    {"Reset to User Default", "恢复为用户默认值", "重設為使用者預設值", "ユーザー既定値に戻す"},
    {"Reset to System Default", "恢复为系统默认值", "重設為系統預設值", "システム既定値に戻す"},
    {"Parameter Defaults", "参数默认值", "參數預設值", "パラメータ既定値"},
    {"Click", "点击", "點擊", "クリック"},
    {"User Default: %s\nClick or right-click to update or reset.",
     "用户默认值：%s\n点击或右键可更新或重置。",
     "使用者預設值：%s\n點擊或右鍵可更新或重設。",
     "ユーザー既定値：%s\nクリック／右クリックで更新またはリセット。"},
    {"System Default: %s\nClick or right-click to save current value as User Default.",
     "系统默认值：%s\n点击或右键可将当前值保存为用户默认值。",
     "系統預設值：%s\n點擊或右鍵可將目前值儲存為使用者預設值。",
     "システム既定値：%s\nクリック／右クリックで現在値を既定値に保存。"},
    {"Click or right-click to Save as User Default or Reset.",
     "点击或右键可保存为用户默认值或重置。",
     "點擊或右鍵可儲存為使用者預設值或重設。",
     "クリック／右クリックで既定値に保存またはリセット。"},

    // --- Board TopOpt Header / Mode / Layout ---
    {"Mode 1: 2D In-Plane Cutout", "模式 1：2D 平面通切", "模式 1：2D 平面通切", "モード 1：2D 平面貫通カット"},
    {"Laser, Waterjet & 2-Axis CNC:\nRemoves full-depth through-cut profiles on flat sheet stock subjected to in-plane tension, compression, and shear.",
     "激光、水刀与 2 轴 CNC：\n在承受面内拉压与剪切的平板上移除贯穿全厚的轮廓。",
     "雷射、水刀與 2 軸 CNC：\n在承受面內拉壓與剪切的平板上移除貫穿全厚的輪廓。",
     "レーザー／ウォータージェット／2軸CNC：\n面内引張・圧縮・せん断を受ける平板から全厚貫通形状を切り抜きます。"},
    {"Mode 2: 2.5D Pocketing & Ribs", "模式 2：2.5D 掏槽与筋板", "模式 2：2.5D 掏槽與筋板", "モード 2：2.5D ポケット加工・リブ"},
    {"Thick CNC Plates & Molded Panels:\nKeeps a continuous outer skin and >= 1.5mm pocket floor to preserve out-of-plane bending & torsion stiffness (I ~ h^3).",
     "厚 CNC 板与模压板：\n保留连续外框与 >= 1.5mm 槽底，维持面外抗弯与抗扭刚度 (I ~ h^3)。",
     "厚 CNC 板與模壓板：\n保留連續外框與 >= 1.5mm 槽底，維持面外抗彎與抗扭剛度 (I ~ h^3)。",
     "厚肉CNCプレート／成形パネル：\n連続外周と 1.5mm 以上のポケット底を残し、面外曲げ・ねじり剛性 (I ~ h^3) を維持します。"},
    {"Manufacturing Mode", "加工模式", "加工模式", "加工モード"},
    {"Mode 1: 2D", "模式 1：2D", "模式 1：2D", "モード 1：2D"},
    {"Mode 2: 2.5D", "模式 2：2.5D", "模式 2：2.5D", "モード 2：2.5D"},
    {"Truss", "桁架", "桁架", "トラス"},
    {"Isogrid", "等格栅", "等格柵", "アイソグリッド"},
    {"SIMP", "SIMP", "SIMP", "SIMP"},
    {"Hole-to-Hole Truss", "孔间桁架", "孔間桁架", "穴間トラス"},
    {"Isogrid Lattice (60 deg)", "等格栅点阵（60°）", "等格柵點陣（60°）", "アイソグリッド格子（60°）"},
    {"SIMP FEA (Auto / Load-Driven)", "SIMP 有限元（自动/载荷驱动）", "SIMP 有限元素（自動/載重驅動）", "SIMP FEA（自動／荷重駆動）"},
    {"Generates clean triangulated trusses directly between detected mounting holes, preserving edge rims and endmill fillet radii.",
     "在识别到的安装孔之间生成规整的三角桁架，并保留边缘框体与铣刀圆角半径。",
     "在識別到的安裝孔之間產生規整的三角桁架，並保留邊緣框體與銑刀圓角半徑。",
     "検出した取付穴間に三角トラスを生成し、外周リムとエンドミルRを維持します。"},
    {"Generates a uniform 60-degree aerospace isogrid pocket pattern clipped cleanly inside the board and hole keep-in zones.",
     "在板件与孔位保留区内生成均匀的 60° 航空等格栅掏槽图案。",
     "在板件與孔位保留區內產生均勻的 60° 航太等格柵掏槽圖案。",
     "板材と穴の保持領域内に均一な 60° アイソグリッドパターンを生成します。"},
    {"Finite-element compliance minimization. Supports 1-Click Auto-SIMP role detection plus full custom support/load control.",
     "有限元柔度最小化优化。支持一键自动识别边界角色及完全自定义约束/载荷。",
     "有限元素柔度最小化最佳化。支援一鍵自動識別邊界角色及完全自訂約束/載重。",
     "有限要素コンプライアンス最小化。ワンクリック自動役割検出とカスタム拘束・荷重設定に対応。"},
    {"Layout Algorithm", "布局算法", "配置演算法", "レイアウト方式"},
    {"Interactive Quick Demo", "交互式快速演示", "互動式快速示範", "インタラクティブデモ"},
    {"Play a built-in animated 4-chapter walkthrough showing Mode 1/2, Auto-SIMP/Truss, pocket editing, and export.",
     "播放内置 4 章节动画演示，了解模式 1/2、Auto-SIMP/桁架、掏槽编辑与导出。",
     "播放內建 4 章節動畫示範，了解模式 1/2、Auto-SIMP/桁架、掏槽編輯與匯出。",
     "モード1/2、Auto-SIMP/トラス、ポケット編集、出力の4章アニメデモを再生します。"},
    {"All %d / %d target boards are DONE and ready for Step 4 Export.",
     "全部 %d / %d 块目标板件已完成，可进行导出。",
     "全部 %d / %d 塊目標板件已完成，可進行匯出。",
     "全 %d / %d 枚の対象板材が完了し、出力可能です。"},
    {"%d of %d target boards optimized.",
     "已完成 %d / %d 块目标板件优化。",
     "已完成 %d / %d 塊目標板件優化。",
     "%d / %d 枚の対象板材を最適化済み。"},
    {"Next Pending Board", "下一块待优化板件", "下一塊待優化板件", "次の未実行板材"},
    {"Auto-Apply Same/Mirror: ON", "自动同步相同/镜像板：开", "自動同步相同/鏡像板：開", "同一／ミラー自動同期：オン"},
    {"Auto-Apply Same/Mirror: OFF", "自动同步相同/镜像板：关", "自動同步相同/鏡像板：關", "同一／ミラー自動同期：オフ"},
    {"Automatically map and apply cutout layouts & edits onto identical or mirror-symmetric boards.",
     "自动将掏槽布局和编辑映射并应用到相同或镜像对称板件。",
     "自動將掏槽配置和編輯映射並套用到相同或鏡像對稱板件。",
     "同一または鏡像対称の板材へカット配置と編集を自動適用します。"},
    {"Auto-apply Same/Symmetric Boards", "自动同步相同/对称板件", "自動同步相同/對稱板件", "同一／対称板材への自動適用"},
    {"ON", "开", "開", "オン"},
    {"OFF", "关", "關", "オフ"},
    {"Sync Now", "立即同步", "立即同步", "今すぐ同期"},
    {"Immediately copy and map this board's cutout layout to all matching siblings.",
     "立即将当前板件的掏槽布局复制并映射到所有匹配板件。",
     "立即將目前板件的掏槽配置複製並映射到所有符合板件。",
     "この板材のカット配置を一致するすべての板材へ即時コピーします。"},
    {"Detected Identical / Mirror Siblings", "检测到的相同 / 镜像板件", "偵測到的相同 / 鏡像板件", "検出された同一／ミラー板材"},

    // --- Board TopOpt Canvas Toolbar & Tooltips ---
    {"Inspect Tool", "检查工具", "檢查工具", "調査ツール"},
    {"Hover over holes, pockets, or symmetry edges to view dimensions and boundary conditions.",
     "悬停在孔、掏槽或对称边上可查看尺寸和边界条件。",
     "懸停在孔、掏槽或對稱邊上可查看尺寸和邊界條件。",
     "穴・ポケット・対称線にカーソルを合わせると寸法や境界条件を表示します。"},
    {"Combine Adjacent Pockets", "合并相邻孔腔", "合併相鄰孔腔", "隣接ポケット結合"},
    {"Click Pocket A, then click an adjacent green-highlighted Pocket B to merge them into a larger cutout.",
     "先点击孔腔 A，再点击相邻绿色高亮的孔腔 B，将其合并为更大开孔。",
     "先點擊孔腔 A，再點擊相鄰綠色高亮的孔腔 B，將其合併為更大開孔。",
     "ポケットAをクリック後、隣接する緑色のポケットBをクリックして結合します。"},
    {"Set Symmetry Axis", "设置对称轴", "設定對稱軸", "対称軸を設定"},
    {"Click two points or holes on the canvas to define a custom mirror symmetry axis for pockets & FEA.",
     "在画布上点击两个点或孔，为掏槽和有限元定义自定义镜像对称轴。",
     "在畫布上點擊兩個點或孔，為掏槽和有限元素定義自訂鏡像對稱軸。",
     "キャンバス上の2点または穴をクリックしてカスタム鏡像対称軸を定義します。"},
    {"Tag Hole Role (Auto-SIMP)", "标记孔角色（Auto-SIMP）", "標記孔角色（Auto-SIMP）", "穴の役割を切替（Auto-SIMP）"},
    {"Click a hole or hole group to cycle its mechanical role: Fixed Support -> Applied Load -> Free.",
     "点击孔或孔组以循环切换力学角色：固定约束 -> 施加载荷 -> 自由。",
     "點擊孔或孔組以循環切換力學角色：固定約束 -> 施加載重 -> 自由。",
     "穴または穴グループをクリックして役割を切替：固定 -> 荷重 -> 自由。"},
    {"Add Fixed Support", "添加固定约束", "新增固定約束", "固定拘束を追加"},
    {"Click a mounting hole to restrain displacement (zero DOF) at that boundary for SIMP FEA.",
     "点击安装孔以固定其位移（零自由度），作为 SIMP 有限元约束。",
     "點擊安裝孔以固定其位移（零自由度），作為 SIMP 有限元素約束。",
     "取付穴をクリックして変位を拘束し、SIMP FEA の固定条件にします。"},
    {"Add Applied Force Load", "添加施加载荷", "新增施加載重", "荷重を追加"},
    {"Click a hole or board point to apply the active (Fx, Fy, Fz) force vector for SIMP FEA.",
     "点击孔或板面位置以施加当前 (Fx, Fy, Fz) 力向量。",
     "點擊孔或板面位置以施加目前 (Fx, Fy, Fz) 力向量。",
     "穴または板面をクリックして現在の (Fx, Fy, Fz) 荷重ベクトルを適用します。"},
    {"Cancel / Restore Cutout Pocket", "取消 / 恢复掏槽孔腔", "取消 / 復原掏槽孔腔", "ポケットの解除／復元"},
    {"Click any generated pocket to keep that region solid (cancel removal) or restore it as a cutout.",
     "点击任意已生成的掏槽，可保留该区域为实体（取消切除）或恢复为掏槽。",
     "點擊任意已產生的掏槽，可保留該區域為實體（取消切除）或復原為掏槽。",
     "生成済みポケットをクリックしてソリッドに戻す（解除）か、再びカットに戻します。"},
    {"Add Keep-In Zone", "添加保留区", "新增保留區", "保持領域を追加"},
    {"Click a canvas location to lock a solid circular keep-in boss that optimization cannot cut away.",
     "点击画布位置锁定一个圆形实体保留区，优化不会切除该区域。",
     "點擊畫布位置鎖定一個圓形實體保留區，優化不會切除該區域。",
     "キャンバス上をクリックして最適化で削らない円形の保持領域を配置します。"},
    {"Add Void Zone", "添加镂空区", "新增鏤空區", "除外（空洞）領域を追加"},
    {"Click a canvas location to force a circular empty cutout zone inside the optimized board.",
     "点击画布位置强制在板内添加一个圆形镂空切除区。",
     "點擊畫布位置強制在板內新增一個圓形鏤空切除區。",
     "キャンバス上をクリックして強制的に切り抜く円形ボイド領域を配置します。"},
    {"Eraser (Click Item to Delete)", "橡皮擦（点击删除）", "橡皮擦（點擊刪除）", "消しゴム（クリックで削除）"},
    {"Click any green Keep-In pad, red Void circle, manual support/load, or custom symmetry line on the canvas to remove it.",
     "点击画布上任意绿色保留区、红色镂空圆、手动约束/载荷或自定义对称线将其删除。",
     "點擊畫布上任意綠色保留區、紅色鏤空圓、手動約束/載重或自訂對稱線將其刪除。",
     "キャンバス上の緑の保持円、赤のボイド円、手動拘束/荷重、カスタム対称線をクリックして削除します。"},
    {"Undo Last Edit", "撤销上一步编辑", "復原上一步編輯", "元に戻す"},
    {"Step back the previous canvas or pocket edit on this board.",
     "撤销当前板件上一次画布或孔腔编辑。",
     "復原目前板件上一次畫布或孔腔編輯。",
     "この板材の直前のキャンバス／ポケット編集を取り消します。"},
    {"Clear Canvas Edits", "清除画布编辑", "清除畫布編輯", "キャンバス編集をクリア"},
    {"Remove void/keep-in circles or custom symmetry line on this board.",
     "移除当前板件的保留/镂空圆或自定义对称线。",
     "移除目前板件的保留/鏤空圓或自訂對稱線。",
     "この板材の保持／ボイド円やカスタム対称線を削除します。"},
    {"Clear All Canvas Edits", "清除全部画布编辑", "清除全部畫布編輯", "すべてのキャンバス編集を削除"},
    {"Clear Keep-In / Void Circles (%zu)", "清除保留/镂空圆 (%zu)", "清除保留/鏤空圓 (%zu)", "保持／ボイド円を削除 (%zu)"},
    {"Reset Custom Symmetry Line", "重置自定义对称线", "重設自訂對稱線", "カスタム対称線をリセット"},
    {"Clear Manual Supports & Loads", "清除手动约束与载荷", "清除手動約束與載重", "手動拘束・荷重を削除"},
    {"Fit Board to Canvas", "适应画布大小", "符合畫布大小", "キャンバス全体に表示"},
    {"Reset pan and zoom so the entire 2D board profile fits comfortably in the canvas.",
     "重置平移与缩放，使整个 2D 板件轮廓完整显示在画布内。",
     "重設平移與縮放，使整個 2D 板件輪廓完整顯示在畫布內。",
     "パン・ズームをリセットし、2D板材全体がキャンバスに収まるようにします。"},
    {"Tool: Inspect", "工具：检查", "工具：檢查", "ツール：調査"},
    {"Tool: Add Support", "工具：固定约束", "工具：固定約束", "ツール：固定拘束"},
    {"Tool: Add Load", "工具：施加载荷", "工具：施加載重", "ツール：荷重追加"},
    {"Tool: Keep-In", "工具：保留区", "工具：保留區", "ツール：保持領域"},
    {"Tool: Void", "工具：镂空区", "工具：鏤空區", "ツール：ボイド"},
    {"Tool: Toggle Cutout", "工具：取消/恢复掏槽", "工具：取消/復原掏槽", "ツール：ポケット切替"},
    {"Tool: Combine Pockets", "工具：合并孔腔", "工具：合併孔腔", "ツール：ポケット結合"},
    {"Tool: Symmetry Line", "工具：对称线", "工具：對稱線", "ツール：対称線"},
    {"Tool: Tag Hole Role", "工具：标记孔角色", "工具：標記孔角色", "ツール：穴役割切替"},
    {"Tool: Eraser", "工具：橡皮擦", "工具：橡皮擦", "ツール：消しゴム"},

    // --- Board TopOpt Canvas Overlay & Hints ---
    {"Density", "密度", "密度", "密度"},
    {"Stress (MPa)", "应力 (MPa)", "應力 (MPa)", "応力 (MPa)"},
    {"Disp (mm)", "位移 (mm)", "位移 (mm)", "変位 (mm)"},
    {"Cutouts", "掏槽", "掏槽", "ポケット"},
    {"Skeleton", "骨架", "骨架", "骨格"},
    {"Symmetry", "对称", "對稱", "対称"},
    {"Keep-In", "保留区", "保留區", "保持領域"},
    {"Labels", "标签", "標籤", "ラベル"},
    {"Double-Sided", "双面", "雙面", "両面"},
    {"Single-Sided", "单面", "單面", "片面"},
    {"MODE 1: 2D In-Plane Through-Cut (t=%.2fmm)",
     "模式 1：2D 平面通切 (t=%.2fmm)",
     "模式 1：2D 平面通切 (t=%.2fmm)",
     "モード 1：2D 平面貫通カット (t=%.2fmm)"},
    {"MODE 2: 2.5D %s | Floor %.2fmm | Pocket Depth %.2fmm",
     "模式 2：2.5D %s | 槽底 %.2fmm | 槽深 %.2fmm",
     "模式 2：2.5D %s | 槽底 %.2fmm | 槽深 %.2fmm",
     "モード 2：2.5D %s | 底厚 %.2fmm | 深さ %.2fmm"},
    {"Right-drag: Pan | Scroll: Zoom",
     "右键拖动：平移 | 滚轮：缩放",
     "右鍵拖曳：平移 | 滾輪：縮放",
     "右ドラッグ：パン | ホイール：ズーム"},
    {"Toggle Cutout: Click any pocket to cancel (keep solid) or restore it",
     "切换掏槽：点击任意孔腔以取消（保留实体）或恢复",
     "切換掏槽：點擊任意孔腔以取消（保留實體）或復原",
     "ポケット切替：クリックで解除（ソリッド化）または復元"},
    {"Combine Pockets: Click Pocket A, then an adjacent GREEN Pocket B to merge",
     "合并孔腔：点击孔腔 A，再点击相邻绿色孔腔 B 进行合并",
     "合併孔腔：點擊孔腔 A，再點擊相鄰綠色孔腔 B 進行合併",
     "ポケット結合：ポケットA → 隣接する緑色のポケットBをクリックして結合"},
    {"Symmetry Line: Click 2 points/holes to set a custom symmetry axis",
     "对称线：点击 2 个点或孔设置自定义对称轴",
     "對稱線：點擊 2 個點或孔設定自訂對稱軸",
     "対称線：2点／穴をクリックしてカスタム対称軸を設定"},
    {"Add Support: Click bolt holes to fix boundary nodes for FEA",
     "添加约束：点击螺栓孔固定有限元边界节点",
     "新增約束：點擊螺栓孔固定有限元素邊界節點",
     "固定拘束：ボルト穴をクリックして FEA の固定節点を追加"},
    {"Add Load: Click hole/point to apply (Fx, Fy, Fz) force for FEA",
     "添加载荷：点击孔或位置施加 (Fx, Fy, Fz) 载荷",
     "新增載重：點擊孔或位置施加 (Fx, Fy, Fz) 載重",
     "荷重追加：穴または点をクリックして (Fx, Fy, Fz) 荷重を適用"},
    {"Tag Hole Role: Click a hole/group to cycle Fixed (Green) -> Load (Red) -> Free",
     "标记孔角色：点击孔/孔组循环切换 固定（绿）-> 载荷（红）-> 自由",
     "標記孔角色：點擊孔/孔組循環切換 固定（綠）-> 載重（紅）-> 自由",
     "穴役割：クリックで 固定（緑）-> 荷重（赤）-> 自由 を切替"},
    {"Eraser: Click any void/keep-in circle, support/load, or custom symmetry line to delete (Ctrl+Z to undo)",
     "橡皮擦：点击任意镂空/保留圆、约束/载荷或自定义对称线删除（Ctrl+Z 撤销）",
     "橡皮擦：點擊任意鏤空/保留圓、約束/載重或自訂對稱線刪除（Ctrl+Z 復原）",
     "消しゴム：円・拘束/荷重・カスタム対称線をクリックで削除（Ctrl+Z で元に戻す）"},

    // --- Board TopOpt Right Controls Panel ---
    {"Advanced", "高级选项", "進階選項", "詳細設定"},
    {"Show Advanced Settings", "显示高级设置", "顯示進階設定", "詳細設定を表示"},
    {"Simple (Unchecked): Essential controls only.\nAdvanced (Checked): Hole keep-in, skin width, pitch, manual FEA, and solver tuning.",
     "简洁模式（未勾选）：仅显示核心选项。\n高级模式（已勾选）：孔保留区、外框宽度、节距、手动 FEA 与求解器参数。",
     "簡潔模式（未勾選）：僅顯示核心選項。\n進階模式（已勾選）：孔保留區、外框寬度、節距、手動 FEA 與求解器參數。",
     "シンプル（オフ）：主要項目のみ。\n詳細（オン）：穴保持、外周幅、ピッチ、手動 FEA、ソルバー調整。"},
    {"User Default Settings", "用户默认设置", "使用者預設設定", "ユーザー既定設定"},
    {"Click any 3-dot icon (or right-click a control) to Save/Reset that parameter, or click here to Save/Reset all parameters at once.",
     "点击任意三点图标（或右键控件）保存/重置单项参数，或在此一次保存/重置全部。",
     "點擊任意三點圖示（或右鍵控制項）儲存/重設單項參數，或在此一次儲存/重設全部。",
     "各⋮アイコン（または右クリック）で個別保存／リセット、ここから一括保存／リセットできます。"},
    {"Save All as User Default", "全部保存为用户默认", "全部儲存為使用者預設", "すべてユーザー既定値に保存"},
    {"Reset All to User Default", "全部恢复为用户默认", "全部重設為使用者預設", "すべてユーザー既定値に戻す"},
    {"Reset All to System Default", "全部恢复为系统默认", "全部重設為系統預設", "すべてシステム既定値に戻す"},
    {"Clear Saved User Defaults", "清除已保存的用户默认", "清除已儲存的使用者預設", "保存済み既定値を消去"},
    {"Material", "材料", "材料", "材質"},
    {"Material Preset", "材料预设", "材料預設", "材質プリセット"},
    {"Apply Material CNC Defaults", "应用材料 CNC 默认值", "套用材料 CNC 預設值", "材質の CNC 既定値を適用"},
    {"Set Pocket Floor, Hole Keep-In, and Min Rib Width to recommended defaults for the selected material.",
     "将槽底厚度、孔保留区和最小筋宽设为当前材料的推荐默认值。",
     "將槽底厚度、孔保留區和最小筋寬設為目前材料的推薦預設值。",
     "ポケット底厚・穴保持・最小リブ幅を選択材質の推奨値に設定します。"},
    {"Warning: %s is laminated - 2D Cutout is recommended to avoid delamination.",
     "警告：%s 为层压材料 — 建议使用 2D 通切以防分层。",
     "警告：%s 為層壓材料 — 建議使用 2D 通切以防分層。",
     "警告：%s は積層材のため、剥離防止に 2D 貫通カットを推奨します。"},
    {"CNC & Thickness", "CNC 与板厚", "CNC 與板厚", "CNC・板厚"},
    {"2.5D Pocketing Setup:", "2.5D 掏槽设置：", "2.5D 掏槽設定：", "2.5D ポケット設定："},
    {"Pocket Floor (mm)", "槽底厚度 (mm)", "槽底厚度 (mm)", "ポケット底厚 (mm)"},
    {"Chatter Warning: CNC Al floor should be >= 1.50 mm.",
     "振刀警告：CNC 铝板槽底建议 >= 1.50 mm。",
     "振刀警告：CNC 鋁板槽底建議 >= 1.50 mm。",
     "びびり警告：アルミCNCの底厚は 1.50 mm 以上を推奨。"},
    {"Board is too thin (t=%.2fmm) for %.2fmm floor; will cut through.",
     "板厚过薄 (t=%.2fmm)，小于 %.2fmm 槽底要求，将直接切穿。",
     "板厚過薄 (t=%.2fmm)，小於 %.2fmm 槽底要求，將直接切穿。",
     "板厚が薄すぎます (t=%.2fmm / 底厚 %.2fmm)。貫通します。"},
    {"  Pocket Depth: %.2f mm (%s)", "  掏槽深度：%.2f mm（%s）", "  掏槽深度：%.2f mm（%s）", "  ポケット深さ：%.2f mm（%s）"},
    {"per side", "单侧", "單側", "片面あたり"},
    {"top side", "顶面", "頂面", "上面のみ"},
    {"Freeze Hole Keep-In (1.5x-2.0x D)", "按孔径倍比保留 (1.5x-2.0x D)", "按孔徑倍比保留 (1.5x-2.0x D)", "穴径倍率で保持 (1.5x-2.0x D)"},
    {"Freeze Hole Keep-In", "孔保留区", "孔保留區", "穴保持"},
    {"Hole Keep-In Mult", "孔保留倍率", "孔保留倍率", "穴保持倍率"},
    {"Hole Boundary Dist (mm)", "孔边距 (mm)", "孔邊距 (mm)", "穴からの余白 (mm)"},
    {"Outer Skin Width (mm)", "外框宽度 (mm)", "外框寬度 (mm)", "外周リム幅 (mm)"},
    {"Min Cutout R (Endmill)", "最小内圆角 R (铣刀)", "最小內圓角 R (銑刀)", "最小カット R (エンドミル)"},
    {"Strut / Rib Width (mm)", "筋条 / 梁宽 (mm)", "筋條 / 樑寬 (mm)", "リブ／ストラット幅 (mm)"},
    {"Rule: Rib (%.1fmm) < 2x Tool Dia (%.1fmm)",
     "规则：筋宽 (%.1fmm) < 2×刀具直径 (%.1fmm)",
     "規則：筋寬 (%.1fmm) < 2×刀具直徑 (%.1fmm)",
     "規約：リブ幅 (%.1fmm) < 工具径の2倍 (%.1fmm)"},
    {"Fix", "修正", "修正", "修正"},
    {"Weight Goal:", "减重目标：", "減重目標：", "軽量化目標："},
    {"Heavy (60%)", "高刚度 (60%)", "高剛性 (60%)", "高剛性 (60%)"},
    {"Balanced (45%)", "均衡 (45%)", "均衡 (45%)", "バランス (45%)"},
    {"Light (30%)", "轻量化 (30%)", "輕量化 (30%)", "軽量 (30%)"},
    {"Auto Mesh: %.1f mm | %d iters | Heaviside 0/1",
     "自动网格：%.1f mm | %d 次迭代 | Heaviside 0/1",
     "自動網格：%.1f mm | %d 次疊代 | Heaviside 0/1",
     "自動メッシュ：%.1f mm | %d 反復 | Heaviside 0/1"},
    {"Edge Node Step (mm)", "边缘节点步距 (mm)", "邊緣節點步距 (mm)", "外周ノード間隔 (mm)"},
    {"Isogrid Pitch (mm)", "等格栅节距 (mm)", "等格柵節距 (mm)", "アイソグリッド間隔 (mm)"},
    {"Lattice Angle (deg)", "格栅角度 (°)", "格柵角度 (°)", "格子角度 (°)"},
    {"Target Solid %", "目标实体占比 %", "目標實體佔比 %", "目標ソリッド率 %"},
    {"Mesh Size (mm)", "网格尺寸 (mm)", "網格尺寸 (mm)", "メッシュサイズ (mm)"},
    {"Max Iterations", "最大迭代次数", "最大疊代次數", "最大反復数"},
    {"Heaviside 0/1 Projection", "Heaviside 0/1 投影", "Heaviside 0/1 投影", "Heaviside 0/1 投影"},
    {"Custom Pad Radius (mm)", "自定义区域半径 (mm)", "自訂區域半徑 (mm)", "カスタム領域半径 (mm)"},
    {"Custom Keep-In / Void Pads (%zu):", "自定义保留/镂空区 (%zu)：", "自訂保留/鏤空區 (%zu)：", "カスタム保持／ボイド (%zu)："},
    {"Symmetry (C1=C2)", "对称 (C1=C2)", "對稱 (C1=C2)", "対称 (C1=C2)"},
    {"Enforce Symmetric Contours (C1 = C2 / D_N)", "强制轮廓对称 (C1 = C2 / D_N)", "強制輪廓對稱 (C1 = C2 / D_N)", "輪郭の対称性を強制 (C1 = C2 / D_N)"},
    {"Mirror or rotationally replicate cutouts across symmetry lines.",
     "沿对称线镜像或旋转复制掏槽轮廓。",
     "沿對稱線鏡像或旋轉複製掏槽輪廓。",
     "対称線を基準にカット形状を鏡像または回転コピーします。"},
    {"Shape: Circular (infinite lines) — select N below",
     "形状：圆形（无穷多条对称线）— 请在下方选择 N",
     "形狀：圓形（無窮多條對稱線）— 請在下方選擇 N",
     "形状：円形（無限対称）— 下で N を選択"},
    {"Shape: Circular + %d-fold Bolt Symmetry",
     "形状：圆形 + %d 重螺栓孔对称",
     "形狀：圓形 + %d 重螺栓孔對稱",
     "形状：円形 + %d 回ボルト対称"},
    {"Axis: %d-fold Rotational (err=%.2f mm)",
     "对称轴：%d 重旋转对称 (误差=%.2f mm)",
     "對稱軸：%d 重旋轉對稱 (誤差=%.2f mm)",
     "対称軸：%d 回回転対称 (誤差=%.2f mm)"},
    {"Axis: %s (err=%.2f mm)", "对称轴：%s (误差=%.2f mm)", "對稱軸：%s (誤差=%.2f mm)", "対称軸：%s (誤差=%.2f mm)"},
    {"Custom User Line", "自定义对称线", "自訂對稱線", "カスタム線"},
    {"Auto-Detected (1 line)", "自动检测（1 条线）", "自動偵測（1 條線）", "自動検出（1 本）"},
    {"No auto-symmetry found. Click 'Draw Line' to set one.",
     "未检测到对称轴。点击「画对称线」手动设置。",
     "未偵測到對稱軸。點擊「畫對稱線」手動設定。",
     "対称軸が見つかりません。「対称線を引く」で設定できます。"},
    {"Rotational (N-fold)", "旋转对称 (N 重)", "旋轉對稱 (N 重)", "回転対称 (N回)"},
    {"Rotational / Radial Symmetry (D_N)", "旋转 / 径向对称 (D_N)", "旋轉 / 徑向對稱 (D_N)", "回転／放射対称 (D_N)"},
    {"Use N radial symmetry lines around the board center (spokes/sectors).\nEssential for circular disks, hubs, flanges, and wheels.",
     "绕板件中心使用 N 条径向对称线（辐条/扇区）。\n适用于圆盘、轮毂、法兰和车轮。",
     "繞板件中心使用 N 條徑向對稱線（輻條/扇區）。\n適用於圓盤、輪轂、法蘭和車輪。",
     "板材中心周りに N 本の放射対称線を使用します。\n円盤・ハブ・フランジ・ホイールに必須です。"},
    {"Sym Lines (N)", "对称线数 (N)", "對稱線數 (N)", "対称線数 (N)"},
    {"Quick:", "快捷：", "快捷：", "クイック："},
    {"Axis Angle (deg)", "轴角度 (°)", "軸角度 (°)", "軸角度 (°)"},
    {"Mirror Cancel & Combine Edits", "镜像同步取消与合并编辑", "鏡像同步取消與合併編輯", "解除／結合編集も対称適用"},
    {"Auto-Detect Axis", "自动检测对称轴", "自動偵測對稱軸", "対称軸を自動検出"},
    {"Draw Line", "画对称线", "畫對稱線", "対称線を引く"},
    {"Auto-Merge Skinny Slivers (Uniform)", "自动合并细长狭条（均匀化）", "自動合併細長狹條（均勻化）", "細い隙間を自動結合"},
    {"Auto-Merge Skinny Slivers", "自动合并细长狭条", "自動合併細長狹條", "細い隙間を自動結合"},
    {"Only Connect Selected Holes", "仅连接所选孔", "僅連接所選孔", "選択した穴のみ接続"},
    {"Select Truss Holes", "选择桁架孔", "選擇桁架孔", "トラス穴を選択"},
    {"Auto-SIMP", "自动 SIMP", "自動 SIMP", "自動 SIMP"},
    {"Auto-SIMP Mode (Recommended)", "自动 SIMP 模式（推荐）", "自動 SIMP 模式（建議）", "自動 SIMP モード（推奨）"},
    {"Auto-SIMP Mode", "自动 SIMP 模式", "自動 SIMP 模式", "自動 SIMP モード"},
    {"Manual FEA boundary conditions active.", "当前使用手动 FEA 边界条件。", "目前使用手動 FEA 邊界條件。", "手動 FEA 境界条件が有効です。"},
    {"Reset to 1-Click Auto-SIMP", "切回一键 Auto-SIMP", "切回一鍵 Auto-SIMP", "ワンクリック自動 SIMP に戻す"},
    {"Load Scenario", "载荷工况", "載重工況", "荷重ケース"},
    {"Omnidirectional Stiffness (Default)", "全向刚度（默认）", "全向剛性（預設）", "全方向剛性（既定）"},
    {"In-Plane Pull / Push (Axial)", "面内拉/压（轴向）", "面內拉/壓（軸向）", "面内引張／圧縮（軸方向）"},
    {"Transverse Shear / Bending", "横向剪切/弯曲", "橫向剪切/彎曲", "横せん断／曲げ"},
    {"Bearing / Shaft Torque", "轴承/轴扭矩", "軸承/軸扭矩", "軸受／シャフトトルク"},
    {"Out-of-Plane Bending (2.5D)", "面外弯曲 (2.5D)", "面外彎曲 (2.5D)", "面外曲げ (2.5D)"},
    {"Working Load (N)", "工作载荷 (N)", "工作載重 (N)", "作用荷重 (N)"},
    {"Fixed: %zu", "固定：%zu", "固定：%zu", "固定：%zu"},
    {"Loaded: %zu", "载荷：%zu", "載重：%zu", "荷重：%zu"},
    {"FIXED", "固定", "固定", "固定"},
    {"LOAD", "载荷", "載重", "荷重"},
    {"MIXED", "混合", "混合", "混在"},
    {"FREE", "自由", "自由", "自由"},
    {"Large Bores", "大孔", "大孔", "大径穴"},
    {"Advanced Manual FEA (Fx/Fy/Fz, Mesh)", "高级手动 FEA（Fx/Fy/Fz、网格）", "進階手動 FEA（Fx/Fy/Fz、網格）", "詳細手動 FEA（Fx/Fy/Fz・メッシュ）"},
    {"Switch to Full Manual FEA", "切换为完全手动 FEA", "切換為完全手動 FEA", "完全手動 FEA に切替"},
    {"Quick-Assign Hole Groups:", "快捷分配孔组：", "快捷分配孔組：", "穴グループ一括割当："},
    {"Supports (%zu)", "约束 (%zu)", "約束 (%zu)", "拘束 (%zu)"},
    {"Loads (%zu)", "载荷 (%zu)", "載重 (%zu)", "荷重 (%zu)"},
    {"Clear", "清除", "清除", "クリア"},
    {"Compliance", "柔度", "柔度", "コンプライアンス"},
    {"DONE  -%.1f%% | %zu cuts", "已完成  -%.1f%% | %zu 个孔腔", "已完成  -%.1f%% | %zu 個孔腔", "完了  -%.1f%% | %zu カット"},
    {"Mass: %.1f g -> %.1f g (-%.1f%%)  |  Pockets: %d / %zu",
     "质量：%.1f g -> %.1f g (-%.1f%%)  |  孔腔：%d / %zu",
     "質量：%.1f g -> %.1f g (-%.1f%%)  |  孔腔：%d / %zu",
     "質量：%.1f g -> %.1f g (-%.1f%%)  |  ポケット：%d / %zu"},
    {"Stress: %.1f MPa (SF %.2f)  |  Disp: %.4f mm",
     "应力：%.1f MPa (安全系数 %.2f)  |  位移：%.4f mm",
     "應力：%.1f MPa (安全係數 %.2f)  |  位移：%.4f mm",
     "応力：%.1f MPa (安全率 %.2f)  |  変位：%.4f mm"},
    {"Manage Individual Pockets", "管理单个孔腔", "管理單個孔腔", "ポケット個別管理"},
    {"Pocket #%zu", "孔腔 #%zu", "孔腔 #%zu", "ポケット #%zu"}
};

const std::unordered_map<std::string_view, const TranslationRow*>& getLookupMap() {
    static const auto kMap = []() {
        std::unordered_map<std::string_view, const TranslationRow*> m;
        m.reserve(std::size(kTranslations) * 2);
        for (const auto& row : kTranslations) {
            m.emplace(row.en, &row);
        }
        return m;
    }();
    return kMap;
}

void decodeUtf8NonAscii(const char* s, std::vector<uint32_t>& out) {
    if (!s) return;
    const unsigned char* p = reinterpret_cast<const unsigned char*>(s);
    while (*p) {
        uint32_t cp = 0;
        if (*p < 0x80) {
            ++p;
            continue;
        } else if ((*p & 0xE0) == 0xC0 && p[1]) {
            cp = ((p[0] & 0x1F) << 6) | (p[1] & 0x3F);
            p += 2;
        } else if ((*p & 0xF0) == 0xE0 && p[1] && p[2]) {
            cp = ((p[0] & 0x0F) << 12) | ((p[1] & 0x3F) << 6) | (p[2] & 0x3F);
            p += 3;
        } else if ((*p & 0xF8) == 0xF0 && p[1] && p[2] && p[3]) {
            cp = ((p[0] & 0x07) << 18) | ((p[1] & 0x3F) << 12) | ((p[2] & 0x3F) << 6) | (p[3] & 0x3F);
            p += 4;
        } else {
            ++p;
            continue;
        }
        if (cp >= 0x80 && cp <= 0xFFFF) {
            out.push_back(cp);
        }
    }
}

} // namespace

UiLanguage currentLanguage() {
    int v = g_lang.load(std::memory_order_relaxed);
    if (v < 0 || v > 3) return UiLanguage::En;
    return static_cast<UiLanguage>(v);
}

void setLanguage(UiLanguage lang) {
    int v = static_cast<int>(lang);
    if (v < 0 || v > 3) v = 0;
    g_lang.store(v, std::memory_order_relaxed);
}

const char* languageDisplayName(UiLanguage lang) {
    switch (lang) {
        case UiLanguage::En:   return "English";
        case UiLanguage::ZhCN: return "简体中文";
        case UiLanguage::ZhTW: return "繁體中文";
        case UiLanguage::JaJP: return "日本語";
    }
    return "English";
}

const char* languageShortName(UiLanguage lang) {
    switch (lang) {
        case UiLanguage::En:   return "EN";
        case UiLanguage::ZhCN: return "简";
        case UiLanguage::ZhTW: return "繁";
        case UiLanguage::JaJP: return "日";
    }
    return "EN";
}

const char* languageCode(UiLanguage lang) {
    switch (lang) {
        case UiLanguage::En:   return "en";
        case UiLanguage::ZhCN: return "zh-CN";
        case UiLanguage::ZhTW: return "zh-TW";
        case UiLanguage::JaJP: return "ja-JP";
    }
    return "en";
}

UiLanguage languageFromCode(const std::string& code) {
    if (code == "zh-CN" || code == "zh_CN" || code == "zh-Hans") return UiLanguage::ZhCN;
    if (code == "zh-TW" || code == "zh_TW" || code == "zh-Hant" || code == "zh-HK") return UiLanguage::ZhTW;
    if (code == "ja-JP" || code == "ja_JP" || code == "ja") return UiLanguage::JaJP;
    return UiLanguage::En;
}

const char* tr(const char* enKey) {
    if (!enKey) return "";
    UiLanguage lang = currentLanguage();
    if (lang == UiLanguage::En) return enKey;

    const auto& map = getLookupMap();
    auto it = map.find(enKey);
    if (it == map.end()) return enKey;

    const TranslationRow* row = it->second;
    switch (lang) {
        case UiLanguage::ZhCN: return (row->zhCN && row->zhCN[0]) ? row->zhCN : enKey;
        case UiLanguage::ZhTW: return (row->zhTW && row->zhTW[0]) ? row->zhTW : enKey;
        case UiLanguage::JaJP: return (row->jaJP && row->jaJP[0]) ? row->jaJP : enKey;
        case UiLanguage::En:   break;
    }
    return enKey;
}

void appendAllTranslatedCodepoints(std::vector<uint32_t>& outCodepoints) {
    decodeUtf8NonAscii("简体中文繁體中文日本語·—°×±→Ø", outCodepoints);
    for (const auto& row : kTranslations) {
        decodeUtf8NonAscii(row.en, outCodepoints);
        decodeUtf8NonAscii(row.zhCN, outCodepoints);
        decodeUtf8NonAscii(row.zhTW, outCodepoints);
        decodeUtf8NonAscii(row.jaJP, outCodepoints);
    }
}

} // namespace bto::i18n
