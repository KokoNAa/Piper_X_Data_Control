"""Qt selector for RC3 and Quest collection strategies."""
import json
from pathlib import Path

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

if __package__:
    from .quest_collection import ROOT, DEFAULT, import_strategy, save_replay_start, strategies, training_count, trash_episode
else:
    from quest_collection import ROOT, DEFAULT, import_strategy, save_replay_start, strategies, training_count, trash_episode


def collection_tab(parent=None, root=ROOT, control_config=None, on_pose_added=None, *,
                   rc3_page=None, strategy_list=None, camera_preview=None):
    panel = W.QWidget(parent)
    layout = W.QVBoxLayout(panel)
    split = W.QSplitter()
    layout.addWidget(split)
    strategies_panel = W.QWidget()
    strategies_layout = W.QVBoxLayout(strategies_panel)
    strategies_layout.setContentsMargins(0, 0, 0, 0)
    strategies_layout.addWidget(W.QLabel('采集策略'))
    if strategy_list is None:
        strategy_list = W.QListWidget()
    strategy_list.setAccessibleName('采集策略')
    strategies_layout.addWidget(strategy_list)
    split.addWidget(strategies_panel)

    pages = W.QStackedWidget()
    quest_page = W.QWidget()
    column = W.QVBoxLayout(quest_page)
    column.setContentsMargins(8, 0, 0, 0)
    pages.addWidget(quest_page)
    if rc3_page is not None:
        pages.addWidget(rc3_page)
    split.addWidget(pages)
    split.setChildrenCollapsible(False)
    split.setStretchFactor(0, 0)
    split.setStretchFactor(1, 1)
    split.setSizes([206, 1180])

    import_button = W.QPushButton('导入采集策略 JSON')
    sample_button = W.QPushButton('保存策略模板')
    open_button = W.QPushButton('打开录制目录')
    pose_button = W.QPushButton('加入返回位姿')
    delete_button = W.QPushButton('删除录制')
    pose_button.setEnabled(False)
    delete_button.setEnabled(False)
    actions = W.QHBoxLayout()
    for button in (import_button, sample_button, open_button, pose_button, delete_button):
        actions.addWidget(button)
    actions.addStretch()
    column.addLayout(actions)
    state = W.QLabel('')
    state.setWordWrap(True)
    column.addWidget(state)
    help_text = W.QLabel('Quest 透视中先松开双握键。右 A 选策略，右 B 开始或保存，'
                         '左 Y 进入下一阶段，按右摇杆选择本策略最近保存的一条。'
                         '真机 Replay 要对齐录制起点，按住右握键才播放，松手保持。')
    help_text.setWordWrap(True)
    column.addWidget(help_text)
    if camera_preview is not None:
        column.addWidget(camera_preview)
    samples = W.QSplitter()
    column.addWidget(samples, 1)
    recordings_panel = W.QWidget()
    recordings_layout = W.QVBoxLayout(recordings_panel)
    recordings_layout.setContentsMargins(0, 0, 0, 0)
    recordings_title = W.QLabel('本策略录制 · 暂无')
    recordings_layout.addWidget(recordings_title)
    episode_list = W.QListWidget()
    episode_list.setAccessibleName('本策略录制')
    recordings_layout.addWidget(episode_list)
    samples.addWidget(recordings_panel)
    details = W.QPlainTextEdit()
    details.setReadOnly(True)
    samples.addWidget(details)
    samples.setSizes([330, 460])

    def selected_strategy():
        item = strategy_list.currentItem()
        return item.data(C.Qt.UserRole) if item else None

    def show_strategy():
        value = selected_strategy()
        if value is not None:
            cameras = '、'.join(value['cameras']) or '关节和手柄'
            lines = [value['name'], value['instruction'], f"相机或数据 · {cameras}",
                     f"录制 {value['min_seconds']}–{value['max_seconds']} 秒", '']
            if value.get('arm') == 'dual':
                lines.extend(['启动方式 · 双臂遥操', '记录左右臂关节、夹爪及关节指令'])
            if 'training_episodes' in value:
                count = training_count(root, value['id'])
                lines.extend([f"训练采集 · {count}/{value['training_episodes']} 条", ''])
            lines.extend(f"{i}. {stage['name']} · {stage['prompt']}"
                         for i, stage in enumerate(value['stages'], 1))
            details.setPlainText('\n'.join(lines))

    def show_episode():
        item = episode_list.currentItem()
        meta = item.data(C.Qt.UserRole) if item else None
        pose_button.setEnabled(bool(meta and control_config and meta.get('arm') == 'right' and meta['status'] == 'complete'
                                    and not meta.get('quality_issues') and not meta.get('fatal')))
        delete_button.setEnabled(bool(meta and meta['status'] in ('complete', 'aborted')))
        if meta:
            start = meta.get('start_joints_deg')
            angles = '、'.join(f'{x:.3f}°' for x in start) if start is not None else '待采集'
            lines = [meta['episode_id'], meta['strategy']['name'],
                     '右臂起点  '+angles,
                     '路径  '+meta['path']]
            if meta.get('left_start_joints_deg') is not None:
                lines.append('左臂起点  '+'、'.join(f"{x:.3f}°" for x in meta['left_start_joints_deg']))
            if 'training_eligible' in meta:
                lines.append('已计入训练' if meta['training_eligible'] else '未计入训练')
            if meta.get('start_gripper_mm') is not None:
                lines.append(f"夹爪起点  {meta['start_gripper_mm']:.1f} mm")
            lines.extend(meta.get('quality_issues', []))
            details.setPlainText('\n'.join(lines))
        else:
            show_strategy()

    snapshots = {'strategies': None, 'episode_view': None}
    catalog = {}
    status_names = {'complete': '已保存', 'recording': '录制中', 'aborted': '未完成'}

    def refresh_episode_list():
        value = selected_strategy()
        strategy_id = value['id'] if value is not None else None
        page = quest_page if value is not None else rc3_page
        if page is not None:
            pages.setCurrentWidget(page)
        matches = [(path, version, data) for path, (version, data) in catalog.items()
                   if data is not None and data['strategy']['id'] == strategy_id]
        view = (strategy_id, [(path, version) for path, version, _ in matches])
        if view == snapshots['episode_view']:
            return
        snapshots['episode_view'] = view
        shown = matches[:100]
        if len(matches) > len(shown):
            count_label = f'{len(matches)} 条（最近 {len(shown)} 条）'
        else:
            count_label = f'{len(matches)} 条' if matches else '暂无'
        recordings_title.setText('本策略录制 · ' + count_label)

        chosen = episode_list.currentItem()
        selected_id = chosen.data(C.Qt.UserRole)['episode_id'] if chosen else None
        previous_signals = episode_list.blockSignals(True)
        episode_list.clear()
        for path, _, meta in shown:
            status = status_names[meta['status']]
            if meta.get('quality_issues') or meta.get('fatal'):
                status = '需复核'
            elif meta.get('training_eligible'):
                status = '已计入训练'
            item = W.QListWidgetItem(meta['episode_id'] + ' · ' + status)
            item.setData(C.Qt.UserRole, {**meta, 'path': str(path.parent)})
            episode_list.addItem(item)
            if meta['episode_id'] == selected_id:
                episode_list.setCurrentItem(item)
        episode_list.blockSignals(previous_signals)
        show_episode()

    def refresh():
        nonlocal catalog
        values = strategies(root)
        strategies_changed = values != snapshots['strategies']
        if strategies_changed:
            snapshots['strategies'] = values
            chosen = strategy_list.currentItem()
            selected = chosen.data(C.Qt.UserRole) if chosen else None
            selected_rc3 = chosen is not None and selected is None
            identifier = selected['id'] if selected is not None else None
            previous_signals = strategy_list.blockSignals(True)
            strategy_list.clear()
            if rc3_page is not None:
                strategy_list.addItem('RC3 · 颜色记忆（内置）')
                if selected_rc3:
                    strategy_list.setCurrentRow(0)
            for value in values:
                item = W.QListWidgetItem(value['name'])
                item.setData(C.Qt.UserRole, value)
                strategy_list.addItem(item)
                if value['id'] == identifier:
                    strategy_list.setCurrentItem(item)
            if not strategy_list.currentItem():
                strategy_list.setCurrentRow(1 if rc3_page is not None else 0)
            strategy_list.blockSignals(previous_signals)
        paths = sorted((Path(root) / 'episodes').glob('*/episode.json'), reverse=True)
        current = {}
        for path in paths:
            try:
                version = path.stat().st_mtime_ns
            except OSError:
                continue
            cached = catalog.get(path)
            if cached is not None and cached[0] == version:
                current[path] = cached
                continue
            try:
                meta = json.loads(path.read_text())
                if (not isinstance(meta['strategy']['id'], str) or
                        not isinstance(meta['episode_id'], str) or meta['status'] not in status_names):
                    meta = None
            except (OSError, ValueError, KeyError, TypeError):
                meta = None
            current[path] = version, meta
        catalog = current
        refresh_episode_list()
        if strategies_changed:
            show_episode()

    def choose_import():
        path, _ = W.QFileDialog.getOpenFileName(panel, '导入采集策略', '', 'JSON (*.json)')
        if path:
            try:
                value = import_strategy(path, root)
                state.setText('已导入 '+value['name']+'。在 Quest 中按右 A 刷新并选择。')
                refresh()
            except (OSError, ValueError) as exc:
                W.QMessageBox.warning(panel, '导入失败', str(exc))

    def save_sample():
        path, _ = W.QFileDialog.getSaveFileName(panel, '保存策略模板', 'my_task.json', 'JSON (*.json)')
        if path:
            try:
                Path(path).write_text(json.dumps({**DEFAULT, 'id': 'my_task'}, ensure_ascii=False, indent=2)+'\n')
                state.setText('策略模板已保存。修改后可重新导入。')
            except OSError as exc:
                W.QMessageBox.warning(panel, '保存失败', str(exc))

    def open_folder():
        path = Path(root) / 'episodes'
        path.mkdir(parents=True, exist_ok=True)
        G.QDesktopServices.openUrl(C.QUrl.fromLocalFile(str(path)))

    def save_start():
        item = episode_list.currentItem()
        if item is None or control_config is None:
            return
        try:
            path = save_replay_start(item.data(C.Qt.UserRole)['path'], control_config)
            state.setText('起点已加入机械臂控制的返回位姿。')
            if on_pose_added is not None:
                on_pose_added(path)
        except (OSError, ValueError, KeyError) as exc:
            W.QMessageBox.warning(panel, '起点位姿保存失败', str(exc))

    def delete_selected():
        item = episode_list.currentItem()
        if item is None:
            return
        meta = item.data(C.Qt.UserRole)
        reply = W.QMessageBox.question(
            panel, '删除录制', f"将录制 {meta['episode_id']} 移入 Ubuntu 回收站？",
            W.QMessageBox.Yes | W.QMessageBox.Cancel, W.QMessageBox.Cancel)
        if reply != W.QMessageBox.Yes:
            return
        try:
            trash_episode(meta['path'], root, C.QFile.moveToTrash)
        except (OSError, ValueError, KeyError) as exc:
            W.QMessageBox.warning(panel, '删除失败', str(exc))
        else:
            details.clear()
            refresh()
            state.setText('所选录制已移入 Ubuntu 回收站。')

    delete_button.clicked.connect(delete_selected)
    pose_button.clicked.connect(save_start)
    import_button.clicked.connect(choose_import)
    sample_button.clicked.connect(save_sample)
    open_button.clicked.connect(open_folder)
    strategy_list.currentItemChanged.connect(refresh_episode_list)
    episode_list.currentItemChanged.connect(show_episode)
    refresh_timer = C.QTimer(panel)
    refresh_timer.timeout.connect(refresh)
    refresh_timer.start(1200)
    refresh()
    return panel
