# WorldOS Football Engine

WorldOSと接続するブラウザ用エンジンの公開配布先です。外部ネットワークやDOMへのアクセスを必要とせず、`football-engine-v1.js` が `globalThis.WorldOSFootballEngine` にAPI v1を公開します。現在呼び出せるのは、22人の試合入力の準備と試合時計のリハーサルです。本試合の選手AIや公式結果の生成は未接続です。

## 開発の担当

| 作業 | 担当と成果物 |
| --- | --- |
| 試合入力と出力の互換性、試合時計、固定刻みの計算 | このリポジトリの実装と回帰テスト。変更はPRで確認する。 |
| DOMなしで動くボール物理、足球接触、練習ドリルのロジック | 切り出したモジュールと、出典・単位・期待結果が明示された公開可能なテストデータをそろえたものから、このリポジトリへ追加する。 |
| 再現と自動検証 | GitHub ActionsでPRとmainを検証。デスクトップでも同じコマンドを実行できる。 |
| PitchLabの練習画面、動作資料室、Sitesへの反映 | 各既存プロジェクトで更新する。共通コードを移す場合は、どちらを正本とするかと取り込み手順をPRで記録する。 |

## 実行

Node.js 24で以下を実行します。依存パッケージのインストールは不要です。

```sh
node --check football-engine-v1.js
node --test
```

テストには架空の22人を使います。入力が途中で拒否されたときの状態、同一時刻の二重積算、一時停止・再開・速度変更、前後半の終了を確認します。画面のホストが新しい時刻系列に切り替わるときは `suspend()` を呼びます。

PRには対象のプレーやAPI、再現条件、前後比較、回帰テスト、実測と仮定の区別を書きます。公開リポジトリに置くデータは公開可能なものに限ります。

## PitchLab independent numerical worker

The worker accepts only self-contained public or artificial fixtures and evaluates deterministic baseline/candidate comparisons without game runtime access. The queued explicit step-context study covers state ownership, one-time event consumption, ordered P08/P09/P10 finalization, independent guard/work ledgers, fail-closed counterexamples, and collection/mirror/rigid-transform invariance. Its scope and 32-recipe matrix are documented in [pitchlab-worker/STEP-CONTEXT-LEDGER.md](pitchlab-worker/STEP-CONTEXT-LEDGER.md).
